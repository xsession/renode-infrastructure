//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Parts;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Texas Instruments ADS1256 (8 inputs) and ADS1255 (2 inputs), 24-bit delta-sigma ADC with PGA 1..64 and data rates of
    /// 2.5 SPS to 30 kSPS (fCLKIN 7.68 MHz), on SPI mode 1; DIN is taken on the falling SCLK edge.
    /// <list type="bullet">
    /// <item>Registers (table 23, reset values): 00h STATUS (ID3..0, ORDER, ACAL, BUFEN, DRDY; x1h), 01h MUX (PSEL, NSEL; 01h),
    /// 02h ADCON (CLK1..0, SDCS1..0, PGA2..0; 20h), 03h DRATE (F0h = 30 kSPS), 04h IO (E0h), 05h..07h OFC, 08h..0Ah FSC
    /// (24 bits, low byte first; set by calibration).</item>
    /// <item>Commands (table 24): WAKEUP 00h/FFh, RDATA 01h, RDATAC 03h, SDATAC 0Fh, RREG 1rh 0nh, WREG 5rh 0nh, SELFCAL F0h,
    /// SELFOCAL F1h, SELFGCAL F2h, SYSOCAL F3h, SYSGCAL F4h, SYNC FCh, STANDBY FDh, RESET FEh. RREG/WREG take n + 1 registers,
    /// wrapping after 0Ah. While data or registers are shifted out, DIN is not decoded, except that RDATAC mode ends on
    /// SDATAC or RESET in any of the data bytes. CS high resets the serial interface.</item>
    /// <item>DRDY (the <see cref="Interrupt"/> pin, active low, and STATUS bit 0) falls with a new result and goes high when all
    /// 24 bits were read with RDATA/RDATAC; a result that is not read is replaced with DRDY high during the update. Data:
    /// 24 bits two's complement, 1 LSB = 2 VREF / (PGA (2^23 − 1)), clipping at 7FFFFFh / 800000h.</item>
    /// <item>Times: the first result after SYNC + WAKEUP, a WAKEUP from standby (+ 256 tCLKIN), a reset or a calibration settles
    /// in one conversion, t18 of table 13; then one result per 1 / data rate. Calibration: table 19 (offset), 20 (self gain),
    /// 21 (SELFCAL), 22 (system gain), all scaled with fCLKIN. Power-up and RESET end with a self-calibration. ACAL = 1: a WREG
    /// that changes PGA, DRATE or BUFEN starts a self-calibration.</item>
    /// <item>Self-calibration writes the ideal OFC (0) and FSC of table 18 for the data rate; system offset calibration sets OFC
    /// to the code of the input of that moment, system gain calibration sets FSC so that the input gives full scale.</item>
    /// </list>
    /// The inputs are <see cref="Input0"/> .. <see cref="Input7"/> and <see cref="Common"/> (AINCOM), volts against AGND.
    /// Source: ADS1255/ADS1256 data sheet SBAS288K (register map, command definitions, data format, tables 13..22, DRDY,
    /// synchronisation, standby, reset and power-up text).
    /// Chosen here, not stated in the data sheet (or not readable in it): the ID bits (<c>id</c>, default 3: forum reports;
    /// TI says they are internal and may differ); the use of OFC and FSC: code = (ideal − OFC) · FSC / ideal FSC of the data
    /// rate (equation 3's structure with table 18's ideal values); rounding to the nearest code; that a calibration time of
    /// tables 19..22 ends with DRDY low; how long DRDY is high during an update of unread data (4 tCLKIN here); the order of
    /// the data bits with ORDER = 1 is applied, the data rate code between table rows gives the nearest lower row. Not
    /// modelled: the SYNC/PDWN and RESET pins, power-down, the buffer, sensor-detect currents, the GPIO pins D0..D3 (the IO
    /// register only stores), CLKOUT, the SCLK reset pattern and the 32-DRDY SCLK timeout, noise.
    /// </summary>
    [Chip("ADS1256", 0)]
    [Chip("ADS1255", 0, "inputs=2")]
    public class ADS1256 : SensorChip
    {
        public ADS1256(IMachine machine, int inputs = 8, double reference = 2.5, double clock = 7.68e6, int id = 3) : base(machine)
        {
            if(inputs != 2 && inputs != 8)
            {
                throw new ArgumentException("The ADS1255 has 2 inputs, the ADS1256 8");
            }
            this.inputs = inputs;
            this.id = id & 0xF;
            Reference = reference;
            ClockFrequency = clock;
            Reset();
        }

        [Measures("V", 0, 5)] public double Input0 { get => volts[0]; set => volts[0] = value; }
        [Measures("V", 0, 5)] public double Input1 { get => volts[1]; set => volts[1] = value; }
        [Measures("V", 0, 5)] public double Input2 { get => volts[2]; set => volts[2] = value; }
        [Measures("V", 0, 5)] public double Input3 { get => volts[3]; set => volts[3] = value; }
        [Measures("V", 0, 5)] public double Input4 { get => volts[4]; set => volts[4] = value; }
        [Measures("V", 0, 5)] public double Input5 { get => volts[5]; set => volts[5] = value; }
        [Measures("V", 0, 5)] public double Input6 { get => volts[6]; set => volts[6] = value; }
        [Measures("V", 0, 5)] public double Input7 { get => volts[7]; set => volts[7] = value; }

        /// <summary>AINCOM, volts.</summary>
        public double Common { get => volts[8]; set => volts[8] = value; }

        /// <summary>VREFP − VREFN (2.5 V on the usual boards).</summary>
        public double Reference { get; set; }

        /// <summary>fCLKIN; the data rates and times of the data sheet are for 7.68 MHz and scale with it.</summary>
        public double ClockFrequency { get; set; }

        public int LastCode => data;

        public byte GetRegister(int index) => ReadRegister(index % RegisterCount);

        public override void Write(byte[] bytes)
        {
            this.Log(LogLevel.Warning, "This chip has no I2C port");
        }

        public override byte[] Read(int count = 1)
        {
            return new byte[count];
        }

        public override byte Transmit(byte value)
        {
            if(output.Count > 0)
            {
                var answer = output.Dequeue();
                if(output.Count == 0 && readingData)
                {
                    readingData = false;
                    SetDrdy(true);                                      // all 24 bits read
                }
                if(continuousRead && (value == 0x0F || value == 0xFE))
                {
                    output.Clear();
                    readingData = false;
                    Command(value);
                }
                return answer;
            }
            if(continuousRead && dataWaiting)
            {
                // RDATAC: the bytes after a DRDY are the data; DIN is watched for SDATAC and RESET
                LoadData();
                return Transmit(value);
            }
            if(writeLeft > 0)
            {
                WriteRegister(writeAt, value);
                writeAt = (writeAt + 1) % RegisterCount;
                if(--writeLeft == 0)
                {
                    RegistersWritten();
                }
                return 0;
            }
            if(second >= 0)
            {
                var n = (value & 0x0F) + 1;
                if(second == 1)
                {
                    for(var i = 0; i < n; i++)
                    {
                        output.Enqueue(ReadRegister((registerAt + i) % RegisterCount));
                    }
                }
                else
                {
                    writeAt = registerAt;
                    writeLeft = n;
                    changed = false;
                }
                second = -1;
                return 0;
            }
            Command(value);
            return 0;
        }

        public override void FinishTransmission()
        {
            output.Clear();                                             // CS high: the serial interface is reset
            readingData = false;
            writeLeft = 0;
            second = -1;
        }

        protected override void PowerOn()
        {
            status = 0x00;
            mux = 0x01;
            adcon = 0x20;
            drate = 0xF0;
            io = 0xE0;
            offset = 0;
            fullScale = IdealFullScale;
            data = 0;
            output.Clear();
            readingData = continuousRead = dataWaiting = false;
            writeLeft = 0;
            second = -1;
            standby = false;
            generation++;
            SetDrdy(true);
            Calibrate(0xF0);                                            // the self-calibration after power-up and reset
        }

        protected override void Sample()
        {
        }

        private void Command(byte value)
        {
            if((value & 0xF0) == 0x10 || (value & 0xF0) == 0x50)
            {
                registerAt = value & 0x0F;
                second = (value & 0xF0) == 0x10 ? 1 : 2;
                return;
            }
            switch(value)
            {
            case 0x00:
            case 0xFF:                                                  // WAKEUP: ends SYNC or standby
                if(synced || standby)
                {
                    var extra = standby ? 256 / ClockFrequency : 0;
                    synced = standby = false;
                    Start(Settling + extra);
                }
                break;
            case 0x01:
                LoadData();
                break;
            case 0x03:
                continuousRead = true;
                LoadData();
                break;
            case 0x0F:
                continuousRead = false;
                break;
            case 0xF0:
            case 0xF1:
            case 0xF2:
            case 0xF3:
            case 0xF4:
                Calibrate(value);
                break;
            case 0xFC:
                synced = true;                                          // SYNC: stops until WAKEUP
                generation++;
                break;
            case 0xFD:
                standby = true;
                generation++;
                break;
            case 0xFE:
                var keep = adcon & 0x60;                                // CLK1..0 are only reset by the RESET pin
                PowerOn();
                adcon = (adcon & ~0x60) | keep;
                break;
            }
        }

        private void LoadData()
        {
            output.Clear();
            var bytes = new[] { (byte)(data >> 16), (byte)(data >> 8), (byte)data };
            foreach(var b in bytes)
            {
                output.Enqueue((status & 0x08) != 0 ? Reverse(b) : b);
            }
            readingData = true;
            dataWaiting = false;
        }

        private byte ReadRegister(int at)
        {
            switch(at)
            {
            case 0: return (byte)(id << 4 | (status & 0x0E) | (drdy ? 1 : 0));
            case 1: return (byte)mux;
            case 2: return (byte)adcon;
            case 3: return (byte)drate;
            case 4: return (byte)io;
            case 5: return (byte)offset;
            case 6: return (byte)(offset >> 8);
            case 7: return (byte)(offset >> 16);
            case 8: return (byte)fullScale;
            case 9: return (byte)(fullScale >> 8);
            default: return (byte)(fullScale >> 16);
            }
        }

        private void WriteRegister(int at, byte value)
        {
            switch(at)
            {
            case 0:
                changed |= ((status ^ value) & 0x02) != 0;
                status = value & 0x0E;
                break;
            case 1:
                mux = value;
                break;
            case 2:
                changed |= ((adcon ^ value) & 0x07) != 0;
                adcon = value & 0x7F;
                break;
            case 3:
                changed |= drate != value;
                drate = value;
                break;
            case 4:
                io = value;
                break;
            case 5: offset = (offset & ~0xFF) | value; break;
            case 6: offset = (offset & ~0xFF00) | value << 8; break;
            case 7: offset = (offset & 0xFFFF) | value << 16; break;
            case 8: fullScale = (fullScale & ~0xFF) | value; break;
            case 9: fullScale = (fullScale & ~0xFF00) | value << 8; break;
            default: fullScale = (fullScale & 0xFFFF) | value << 16; break;
            }
        }

        private void RegistersWritten()
        {
            if(changed && (status & 0x04) != 0)
            {
                Calibrate(0xF0);                                        // ACAL
            }
        }

        private void Calibrate(byte command)
        {
            var row = RateRow;
            double seconds;
            switch(command)
            {
            case 0xF0:
                offset = 0;
                fullScale = IdealFullScale;
                seconds = SelfCalibration(row);
                break;
            case 0xF1:
                offset = 0;
                seconds = OffsetCalibrationTimes[row];
                break;
            case 0xF2:
                fullScale = IdealFullScale;
                seconds = SelfGain(row);
                break;
            case 0xF3:
                offset = Ideal() & 0xFFFFFF;
                seconds = OffsetCalibrationTimes[row];
                break;
            default:
                var ideal = Ideal() - Signed24(offset);
                fullScale = ideal <= 0 ? 0xFFFFFF : (int)Math.Min(0xFFFFFF, Math.Round(IdealFullScale * 8388607.0 / ideal));
                seconds = SystemGainTimes[row];
                break;
            }
            synced = standby = false;
            Start(seconds * 7.68e6 / ClockFrequency);
        }

        private void Start(double first)
        {
            var mine = ++generation;
            SetDrdy(true);
            PartTime.After(machine, first, () => Update(mine));
        }

        private void Update(int mine)
        {
            if(mine != generation)
            {
                return;
            }
            var code = Convert();
            if(!drdy)
            {
                SetDrdy(true);                                          // not read: DRDY high during the update
                PartTime.After(machine, 4 / ClockFrequency, () =>
                {
                    if(mine == generation)
                    {
                        Publish(code);
                    }
                });
            }
            else
            {
                Publish(code);
            }
            PartTime.After(machine, 1 / Rate, () => Update(mine));
        }

        private void Publish(int code)
        {
            data = code;
            dataWaiting = true;
            SetDrdy(false);
        }

        private int Ideal()
        {
            var pga = Math.Min(64, 1 << (adcon & 7));
            var p = mux >> 4;
            var n = mux & 0x0F;
            var vin = Pin(p) - Pin(n);
            var code = Reference <= 0 ? 0 : Math.Round(vin * pga * 8388607 / (2 * Reference));
            return (int)Math.Max(-8388608, Math.Min(8388607, code));
        }

        private int Convert()
        {
            var ideal = (double)Ideal() - Signed24(offset);
            var code = Math.Round(ideal * fullScale / IdealFullScale);
            return (int)Math.Max(-8388608, Math.Min(8388607, code)) & 0xFFFFFF;
        }

        private double Pin(int select)
        {
            if((select & 8) != 0)
            {
                return volts[8];
            }
            return select < inputs ? volts[select] : 0;
        }

        private static int Signed24(int value) => (value & 0x800000) != 0 ? value - 0x1000000 : value;

        private static byte Reverse(byte b)
        {
            var r = 0;
            for(var i = 0; i < 8; i++)
            {
                r |= (b >> i & 1) << (7 - i);
            }
            return (byte)r;
        }

        private void SetDrdy(bool high)
        {
            drdy = high;
            Interrupt.Set(high);
        }

        /// <summary>The row of tables 13 and 18..22 for the DRATE code (the nearest listed rate at or below it).</summary>
        private int RateRow
        {
            get
            {
                for(var i = 0; i < RateCodes.Length; i++)
                {
                    if(drate >= RateCodes[i])
                    {
                        return i;
                    }
                }
                return RateCodes.Length - 1;
            }
        }

        private double Rate => Rates[RateRow] * ClockFrequency / 7.68e6;

        private double Settling => SettlingTimes[RateRow] * 7.68e6 / ClockFrequency;

        private int IdealFullScale => IdealFsc[RateRow];

        private double SelfCalibration(int row)
        {
            if(row >= 3)
            {
                return SelfCalibrationTimes[row];
            }
            return SelfCalibrationFast[row, PgaColumn];
        }

        private double SelfGain(int row)
        {
            if(row >= 3)
            {
                return SelfGainTimes[row];
            }
            return SelfGainFast[row, PgaColumn];
        }

        private int PgaColumn => Math.Min(4, adcon & 7);

        private readonly int inputs, id;
        private readonly double[] volts = new double[9];
        private readonly Queue<byte> output = new Queue<byte>();
        private int status, mux, adcon, drate, io, offset, fullScale, data, writeAt, writeLeft, registerAt, second, generation;
        private bool drdy, readingData, continuousRead, dataWaiting, synced, standby, changed;

        private const int RegisterCount = 11;

        // DRATE codes and rates (register description), from 30 kSPS down
        private static readonly int[] RateCodes = { 0xF0, 0xE0, 0xD0, 0xC0, 0xB0, 0xA1, 0x92, 0x82, 0x72, 0x63, 0x53, 0x43, 0x33, 0x23, 0x13, 0x03 };
        private static readonly double[] Rates = { 30000, 15000, 7500, 3750, 2000, 1000, 500, 100, 60, 50, 30, 25, 15, 10, 5, 2.5 };
        // table 13, t18 in seconds
        private static readonly double[] SettlingTimes = { 0.21e-3, 0.25e-3, 0.31e-3, 0.44e-3, 0.68e-3, 1.18e-3, 2.18e-3, 10.18e-3,
            16.84e-3, 20.18e-3, 33.51e-3, 40.18e-3, 66.84e-3, 100.18e-3, 200.18e-3, 400.18e-3 };
        // table 18, ideal FSC
        private static readonly int[] IdealFsc = { 0x44AC08, 0x44AC08, 0x44AC08, 0x44AC08, 0x494008, 0x494008, 0x494008, 0x3A99A0,
            0x4651F3, 0x3A99A0, 0x4651F3, 0x3A99A0, 0x4651F3, 0x2EE14C, 0x2EE14C, 0x2EE14C };
        // table 19 (self and system offset), 22 (system gain), 20 and 21 from 3750 SPS down (one column)
        private static readonly double[] OffsetCalibrationTimes = { 387e-6, 453e-6, 587e-6, 853e-6, 1.3e-3, 2.3e-3, 4.3e-3, 20.3e-3,
            33.7e-3, 40.3e-3, 67.0e-3, 80.3e-3, 133.7e-3, 200.3e-3, 400.3e-3, 800.3e-3 };
        private static readonly double[] SystemGainTimes = { 417e-6, 484e-6, 617e-6, 884e-6, 1.4e-3, 2.4e-3, 4.4e-3, 20.4e-3,
            33.7e-3, 40.4e-3, 67.0e-3, 80.4e-3, 133.7e-3, 200.4e-3, 400.4e-3, 800.4e-3 };
        private static readonly double[] SelfGainTimes = { 0, 0, 0, 884e-6, 1.4e-3, 2.4e-3, 4.5e-3, 21.0e-3,
            34.1e-3, 41.7e-3, 67.8e-3, 83.0e-3, 135.3e-3, 207.0e-3, 413.7e-3, 827.0e-3 };
        private static readonly double[] SelfCalibrationTimes = { 0, 0, 0, 1.3e-3, 2.0e-3, 3.6e-3, 6.6e-3, 31.2e-3,
            50.9e-3, 61.8e-3, 101.3e-3, 123.2e-3, 202.1e-3, 307.2e-3, 613.8e-3, 1227.2e-3 };
        // tables 20 and 21 for 30000, 15000, 7500 SPS and PGA 1, 2, 4, 8, 16..64
        private static readonly double[,] SelfGainFast = { { 417e-6, 417e-6, 451e-6, 517e-6, 651e-6 },
            { 484e-6, 484e-6, 484e-6, 551e-6, 551e-6 }, { 617e-6, 617e-6, 617e-6, 617e-6, 751e-6 } };
        private static readonly double[,] SelfCalibrationFast = { { 596e-6, 596e-6, 692e-6, 696e-6, 892e-6 },
            { 696e-6, 696e-6, 696e-6, 762e-6, 896e-6 }, { 896e-6, 896e-6, 896e-6, 896e-6, 1029e-6 } };
    }
}
