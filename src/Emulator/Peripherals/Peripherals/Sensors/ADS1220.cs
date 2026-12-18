//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Parts;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Texas Instruments ADS1220, 24-bit delta-sigma ADC with 4 inputs, PGA 1..128, internal 2.048 V reference and temperature
    /// sensor, on SPI mode 1 (CPOL = 0, CPHA = 1).
    /// <list type="bullet">
    /// <item>Commands (table 8-7): RESET 0000 011x, START/SYNC 0000 100x, POWERDOWN 0000 001x, RDATA 0001 xxxx, RREG 0010 rrnn,
    /// WREG 0100 rrnn (nn + 1 registers from rr). Four configuration registers, all 00h after reset. CS high resets the serial
    /// interface. Commands are decoded while the conversion data are shifted out (full duplex).</item>
    /// <item>Reading data: when CS goes low the data buffer (3 bytes, MSB first) is what DOUT shifts out first, with no command;
    /// RDATA loads the shift register with the latest result, RREG with the registers. DRDY (the <see cref="Interrupt"/> pin,
    /// active low, always driven) falls with a new result and goes high on the next SCLK; in continuous mode a result that was
    /// not read is replaced with DRDY high for 2 modulator periods first.</item>
    /// <item>Register 0: MUX[3:0] (AIN pairs, AINx against AVSS, (VREF)/4 and (AVDD − AVSS)/4 monitors, inputs shorted to mid
    /// supply), GAIN[2:0], PGA_BYPASS. Register 1: DR[2:0], MODE[1:0] (normal, duty-cycle, turbo), CM (1 = continuous), TS
    /// (temperature sensor), BCS. Register 2: VREF[1:0] (internal 2.048 V, REFP0−REFN0, AIN0−AIN3, AVDD−AVSS), 50/60, PSW, IDAC.
    /// Register 3: I1MUX, I2MUX, DRDYM.</item>
    /// <item>Single-shot (CM = 0): START/SYNC or any register write starts one conversion; continuous: START/SYNC starts them
    /// (the first one begins 210 tCLK, turbo 114 tCLK, after the command), a register write restarts the current one. The times
    /// are those of table 8-4 in tCLK of 4.096 MHz. POWERDOWN stops after the current conversion; START/SYNC or a register write
    /// wakes the part. After power-up one conversion with the default settings is made, then DRDY is low.</item>
    /// <item>Data: 24 bits two's complement, 1 LSB = (2 · VREF / gain) / 2^24, clipping at 7FFFFFh and 800000h. Temperature
    /// (TS = 1): 14 bits two's complement, left-justified in the 24, 0.03125 °C each.</item>
    /// </list>
    /// Source: ADS1220 data sheet SBAS501D (sections 8.3.13, 8.4, 8.5, 8.6, tables 8-4, 8-6, 8-7, 8-12).
    /// Chosen here, not stated in the data sheet: the code is the input divided by the LSB, rounded to the nearest; the monitors
    /// use gain 1 (the PGA is bypassed for them); RESET leaves the part idle without the power-up conversion; DOUT reads 00h
    /// while nothing is shifted out. Not modelled: DRDYM (DOUT/DRDY as a ready signal), the SPI timeout, the IDACs, burn-out
    /// current sources and low-side switch (stored only), the FIR filter, noise and offset, the external clock pin.
    /// </summary>
    [Chip("ADS1220", 0)]
    public class ADS1220 : SensorChip
    {
        public ADS1220(IMachine machine, double supply = 3.3, double externalReference = 2.5) : base(machine)
        {
            Supply = supply;
            ExternalReference = externalReference;
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            StartSingle();                                              // the conversion after power-up
        }

        /// <summary>AIN0 .. AIN3 against AVSS, volts.</summary>
        [Measures("V", 0, 5.5)] public double Input0 { get; set; }
        [Measures("V", 0, 5.5)] public double Input1 { get; set; }
        [Measures("V", 0, 5.5)] public double Input2 { get; set; }
        [Measures("V", 0, 5.5)] public double Input3 { get; set; }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;

        /// <summary>AVDD − AVSS.</summary>
        public double Supply { get; set; }

        /// <summary>REFP0 − REFN0.</summary>
        public double ExternalReference { get; set; }

        public int LastCode => data;

        public bool PoweredDown => poweredDown;

        public byte GetRegister(int index) => registers[index & 3];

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
            if(drdy == false)
            {
                SetDrdy(true);                                          // the next SCLK after DRDY fell
            }
            byte answer = 0;
            if(outIndex < outLength)
            {
                answer = shiftOut[outIndex++];
            }
            if(writeLeft > 0)
            {
                registers[writeAt] = value;
                writeAt = (writeAt + 1) & 3;
                if(--writeLeft == 0)
                {
                    RegistersWritten();
                }
                return answer;
            }
            Command(value);
            return answer;
        }

        public override void FinishTransmission()
        {
            writeLeft = 0;                                              // CS high: the interface is reset
            LoadData();
        }

        protected override void PowerOn()
        {
            Array.Clear(registers, 0, registers.Length);
            generation++;
            poweredDown = false;
            continuous = false;
            writeLeft = 0;
            data = 0;
            SetDrdy(true);
            LoadData();
        }

        protected override void Sample()
        {
        }

        private void Command(byte value)
        {
            if((value & 0xF0) == 0x40)
            {
                writeAt = value >> 2 & 3;
                writeLeft = (value & 3) + 1;
            }
            else if((value & 0xF0) == 0x20)
            {
                var at = value >> 2 & 3;
                var n = (value & 3) + 1;
                outLength = n;
                outIndex = 0;
                dataLoaded = false;
                for(var i = 0; i < n; i++)
                {
                    shiftOut[i] = registers[(at + i) & 3];
                }
            }
            else if((value & 0xF0) == 0x10)
            {
                LoadData();                                             // RDATA
            }
            else if((value & 0xFE) == 0x06)
            {
                PowerOn();                                              // RESET: defaults, idle
            }
            else if((value & 0xFE) == 0x08)
            {
                poweredDown = false;
                if(Continuous)
                {
                    StartContinuous();
                }
                else
                {
                    StartSingle();
                }
            }
            else if((value & 0xFE) == 0x02)
            {
                poweredDown = true;                                     // after the conversion that runs
                continuous = false;
            }
        }

        private void RegistersWritten()
        {
            poweredDown = false;
            if(continuous && Continuous)
            {
                StartContinuous();                                      // restarts the conversion that runs
            }
            else
            {
                StartSingle();
            }
        }

        private bool Continuous => (registers[1] & 0x04) != 0;

        private int Mode => registers[1] >> 3 & 3;

        private int Rate => registers[1] >> 5 & 7;

        private double TClk => 1 / 4.096e6;

        private void StartSingle()
        {
            continuous = false;
            var mine = ++generation;
            var times = Mode == 2 ? TurboSingle : NormalSingle;         // duty-cycle mode: the normal single-shot times
            var ticks = times[Math.Min(Rate, 6)];
            PartTime.After(machine, ticks * TClk, () =>
            {
                if(mine == generation)
                {
                    Finish();
                }
            });
        }

        private void StartContinuous()
        {
            continuous = true;
            var mine = ++generation;
            var first = (Mode == 2 ? 114 : 210) * TClk;
            PartTime.After(machine, first + Period, () => Next(mine));
        }

        private double Period
        {
            get
            {
                var table = Mode == 2 ? TurboContinuous : Mode == 1 ? DutyContinuous : NormalContinuous;
                return table[Math.Min(Rate, 6)] * TClk;
            }
        }

        private void Next(int mine)
        {
            if(mine != generation)
            {
                return;
            }
            if(!drdy)
            {
                var tmod = Mode == 2 ? 1 / 512e3 : 1 / 256e3;           // unread: DRDY high for 2 tMOD first
                SetDrdy(true);
                PartTime.After(machine, 2 * tmod, () =>
                {
                    if(mine == generation)
                    {
                        Finish();
                    }
                });
            }
            else
            {
                Finish();
            }
            if(poweredDown)
            {
                continuous = false;
                generation++;
                return;
            }
            PartTime.After(machine, Period, () => Next(mine));
        }

        private void Finish()
        {
            data = Convert();
            SetDrdy(false);
            if(outLength == 3 && outIndex == 0 && dataLoaded)
            {
                LoadData();
            }
        }

        private int Convert()
        {
            if((registers[1] & 0x02) != 0)
            {
                var t = (int)Math.Round(Temperature / 0.03125);
                t = Math.Max(-8192, Math.Min(8191, t)) & 0x3FFF;
                return t << 10;
            }
            var mux = registers[0] >> 4;
            var gain = 1 << (registers[0] >> 1 & 7);
            double vin;
            switch(mux)
            {
            case 0: vin = Input0 - Input1; break;
            case 1: vin = Input0 - Input2; break;
            case 2: vin = Input0 - Input3; break;
            case 3: vin = Input1 - Input2; break;
            case 4: vin = Input1 - Input3; break;
            case 5: vin = Input2 - Input3; break;
            case 6: vin = Input1 - Input0; break;
            case 7: vin = Input3 - Input2; break;
            case 8: vin = Input0; break;
            case 9: vin = Input1; break;
            case 10: vin = Input2; break;
            case 11: vin = Input3; break;
            case 12: vin = Reference / 4; gain = 1; break;
            case 13: vin = Supply / 4; gain = 1; break;
            default: vin = 0; break;
            }
            var lsb = 2 * Reference / gain / 16777216.0;
            var code = lsb <= 0 ? 0 : Math.Round(vin / lsb);
            return (int)Math.Max(-8388608, Math.Min(8388607, code)) & 0xFFFFFF;
        }

        private double Reference
        {
            get
            {
                switch(registers[2] >> 6)
                {
                case 1: return ExternalReference;
                case 2: return Input0 - Input3;
                case 3: return Supply;
                default: return 2.048;
                }
            }
        }

        private void LoadData()
        {
            shiftOut[0] = (byte)(data >> 16);
            shiftOut[1] = (byte)(data >> 8);
            shiftOut[2] = (byte)data;
            outIndex = 0;
            outLength = 3;
            dataLoaded = true;
        }

        private void SetDrdy(bool high)
        {
            drdy = high;
            Interrupt.Set(high);
        }

        private readonly byte[] registers = new byte[4];
        private readonly byte[] shiftOut = new byte[4];
        private int data, outIndex, outLength, writeAt, writeLeft, generation;
        private bool drdy, poweredDown, continuous, dataLoaded;

        // table 8-4, tCLK at 4.096 MHz, DR = 000b .. 110b
        private static readonly int[] NormalContinuous = { 204768, 91120, 46128, 23664, 12464, 6896, 4144 };
        private static readonly int[] NormalSingle = { 204850, 91218, 46226, 23762, 12562, 6994, 4242 };
        private static readonly int[] DutyContinuous = { 823120, 364560, 184592, 94736, 49936, 27664, 16656 };
        private static readonly int[] TurboContinuous = { 102384, 45560, 23064, 11832, 6232, 3448, 2072 };
        private static readonly int[] TurboSingle = { 102434, 45618, 23122, 11890, 6290, 3506, 2130 };
    }
}
