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
    /// Texas Instruments ADS1292R (and ADS1292, ADS1291): 24-bit, 2-channel (1 on the ADS1291) analog front end for ECG and
    /// respiration, on SPI mode 1.
    /// <list type="bullet">
    /// <item>Registers (table 16, reset values): 00h ID (73h ADS1292R, 53h ADS1292, 52h ADS1291: REV_ID[7:5], 1, 00, REV_ID[1:0]),
    /// 01h CONFIG1 02h (SINGLE_SHOT, DR), 02h CONFIG2 80h (PDB_LOFF_COMP, PDB_REFBUF, VREF_4V, CLK_EN, INT_TEST, TEST_FREQ),
    /// 03h LOFF 10h, 04h/05h CH1SET/CH2SET 00h (PD, GAIN: 6, 1, 2, 3, 4, 8, 12; MUX), 06h RLD_SENS, 07h LOFF_SENS, 08h LOFF_STAT
    /// 00h, 09h RESP1 00h, 0Ah RESP2 02h, 0Bh GPIO 0Ch.</item>
    /// <item>Commands (table 15): WAKEUP 02h, STANDBY 04h, RESET 06h, START 08h, STOP 0Ah, OFFSETCAL 1Ah, RDATAC 10h (the mode
    /// after power-up), SDATAC 11h, RDATA 12h, RREG 2rh 0nh, WREG 4rh 0nh. In RDATAC mode only SDATAC is taken.</item>
    /// <item>Data: a status word 1100 + LOFF_STAT[4:0] + GPIO[1:0] + 13 zeros, then 24 bits per channel, two's complement, MSB
    /// first, 1 LSB = VREF / (2^23 − 1) at the PGA input times the gain; a powered-down channel gives 0; more SCLKs repeat the
    /// frame. In RDATAC mode the frame is shifted out without a command after DRDY falls; RDATA loads it on request.</item>
    /// <item>DRDY (the <see cref="Interrupt"/> pin, active low) goes high on START and on the first SCLK of a read, low with each
    /// result. Rates: fMOD / 1024 .. fMOD / 16 = 125 .. 8000 SPS (fCLK 512 kHz, fMOD = 128 kHz); the first result after tSETTLE
    /// (table 13: 4100 .. 68 tMOD). Continuous mode until STOP (the conversion in progress completes); single-shot mode: one
    /// result per START, DRDY then stays low. A WREG that changes CONFIG1, RESP1 or RESP2 restarts the filter.</item>
    /// <item>Channel inputs (CHnSET MUX): 0000 the electrodes (<see cref="Channel1"/>, <see cref="Channel2"/>, volts), 0001
    /// shorted, 0011 supply (channel 1: (AVDD + AVSS) / 2, channel 2: DVDD / 4), 0100 temperature (145.3 mV at 25 °C + 490 µV/°C),
    /// 0101 test signal (±(VREFP − VREFN) / 2400, dc or a 1 Hz square wave).</item>
    /// <item>GPIO inputs: 0 = START pin (rising: start, falling: stop), 1 = PWDN/RESET (a falling edge resets).</item>
    /// </list>
    /// Source: ADS1291/ADS1292/ADS1292R data sheet SBAS502C (8.3.8 data format, 8.5.1 SPI interface, 8.5.2 commands, 8.6 register
    /// maps, tables 10, 13, 15..22, the temperature sensor formula).
    /// Chosen here, not stated in the data sheet: codes are rounded to the nearest; the RESP1 reset value is the table's 00h
    /// although its bit 1 is marked "must be 1"; channel 1 of the ADS1292R gives its input voltage (the respiration modulation
    /// and demodulation are not modelled); RLD_MEASURE and the RLDIN/IN3 inputs read 0 V; OFFSETCAL takes one tSETTLE and changes
    /// nothing (no offset is modelled). Not modelled: lead-off detection (LOFF_STAT stays 0), the RLD amplifier, the GPIO pins
    /// (the register only stores), CLK_DIV and an external clock, the 4-tCLK decode time between bytes, power-down timing.
    /// </summary>
    [Chip("ADS1292R", 0)]
    [Chip("ADS1292", 0, "variant=ADS1292")]
    [Chip("ADS1291", 0, "variant=ADS1291")]
    public class ADS1292R : SensorChip
    {
        public ADS1292R(IMachine machine, string variant = "ADS1292R", double analogSupply = 3.0, double digitalSupply = 3.3) : base(machine)
        {
            switch(variant)
            {
            case "ADS1292R": id = 0x73; channels = 2; break;
            case "ADS1292": id = 0x53; channels = 2; break;
            case "ADS1291": id = 0x52; channels = 1; break;
            default: throw new ArgumentException("variant is ADS1292R, ADS1292 or ADS1291");
            }
            AnalogSupply = analogSupply;
            DigitalSupply = digitalSupply;
            Reset();
        }

        /// <summary>IN1P − IN1N, volts.</summary>
        [Measures("V", -2.42, 2.42)] public double Channel1 { get; set; }

        /// <summary>IN2P − IN2N, volts.</summary>
        [Measures("V", -2.42, 2.42)] public double Channel2 { get; set; }

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        public double AnalogSupply { get; set; }

        public double DigitalSupply { get; set; }

        public bool ReadContinuous => continuousRead;

        public byte GetRegister(int index) => registers[index % RegisterCount];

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
            if(!drdy)
            {
                SetDrdy(true);                                          // the first SCLK falling edge
            }
            if(output.Count > 0)
            {
                var answer = output.Dequeue();
                if(repeat)
                {
                    output.Enqueue(answer);                             // the frame repeats with more SCLKs
                }
                if(continuousRead && value == 0x11)
                {
                    StopReading();
                    continuousRead = false;
                }
                return answer;
            }
            if(writeLeft > 0)
            {
                WriteRegister(writeAt, value);
                writeAt = (writeAt + 1) % RegisterCount;
                if(--writeLeft == 0 && restartFilter)
                {
                    restartFilter = false;
                    if(running)
                    {
                        Start();
                    }
                }
                return 0;
            }
            if(second >= 0)
            {
                var n = (value & 0x1F) + 1;
                if(second == 1)
                {
                    StopReading();
                    for(var i = 0; i < n; i++)
                    {
                        output.Enqueue(registers[(registerAt + i) % RegisterCount]);
                    }
                }
                else
                {
                    writeAt = registerAt;
                    writeLeft = n;
                }
                second = -1;
                return 0;
            }
            Command(value);
            return 0;
        }

        public override void FinishTransmission()
        {
            writeLeft = 0;
            second = -1;
            if(!continuousRead)
            {
                StopReading();                                          // CS high ends an RDATA or RREG read
            }
            else if(dataWaiting)
            {
                LoadFrame();                                            // RDATAC: the frame waits for the next read
            }
        }

        public override void OnGPIO(int number, bool value)
        {
            if(number == 0 && value != startPin)
            {
                startPin = value;
                if(value)
                {
                    Start();
                }
                else
                {
                    stopAfterThis = true;
                }
            }
            else if(number == 1 && value != resetPin)
            {
                if(!value && resetPin)
                {
                    Reset();
                }
                resetPin = value;
            }
        }

        public override void Reset()
        {
            var pinStart = startPin;
            var pinReset = resetPin;
            base.Reset();
            startPin = pinStart;
            resetPin = pinReset;
        }

        protected override void PowerOn()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[0] = (byte)id;
            registers[1] = 0x02;
            registers[2] = 0x80;
            registers[3] = 0x10;
            registers[10] = 0x02;
            registers[11] = 0x0C;
            output.Clear();
            continuousRead = true;
            dataWaiting = repeat = false;
            running = stopAfterThis = restartFilter = false;
            writeLeft = 0;
            second = -1;
            frame = new byte[3 + 3 * channels];
            generation++;
            SetDrdy(true);
        }

        protected override void Sample()
        {
        }

        private void Command(byte value)
        {
            if(continuousRead)
            {
                if(value == 0x11)
                {
                    continuousRead = false;
                }
                else if(value == 0x06)
                {
                    PowerOn();                                          // RESET
                }
                else if(value != 0x00)
                {
                    this.Log(LogLevel.Debug, "Command {0:X2} ignored in RDATAC mode", value);
                }
                return;
            }
            if((value & 0xE0) == 0x20 || (value & 0xE0) == 0x40)
            {
                registerAt = value & 0x1F;
                second = (value & 0xE0) == 0x20 ? 1 : 2;
                return;
            }
            switch(value)
            {
            case 0x02:
                standby = false;
                break;
            case 0x04:
                standby = true;
                break;
            case 0x06:
                PowerOn();
                break;
            case 0x08:
                Start();
                break;
            case 0x0A:
                stopAfterThis = true;
                break;
            case 0x10:
                continuousRead = true;
                break;
            case 0x12:
                output.Clear();
                foreach(var b in frame)
                {
                    output.Enqueue(b);
                }
                repeat = true;
                break;
            case 0x1A:
                break;                                                  // OFFSETCAL: no offset is modelled
            }
        }

        private void WriteRegister(int at, byte value)
        {
            if(at == 0 || at == 8)
            {
                return;                                                 // ID and LOFF_STAT are read-only
            }
            if((at == 1 || at == 9 || at == 10) && registers[at] != value)
            {
                restartFilter = true;
            }
            registers[at] = value;
        }

        private void StopReading()
        {
            output.Clear();
            repeat = false;
        }

        private void Start()
        {
            running = true;
            stopAfterThis = false;
            var mine = ++generation;
            SetDrdy(true);
            PartTime.After(machine, Settling * TMod, () => Convert(mine));
        }

        private void Convert(int mine)
        {
            if(mine != generation || standby)
            {
                return;
            }
            BuildFrame();
            dataWaiting = true;
            if(continuousRead)
            {
                LoadFrame();
            }
            SetDrdy(false);
            var single = (registers[1] & 0x80) != 0;
            if(single || stopAfterThis)
            {
                running = false;
                return;
            }
            PartTime.After(machine, Oversampling * TMod, () => Convert(mine));
        }

        private void LoadFrame()
        {
            output.Clear();
            foreach(var b in frame)
            {
                output.Enqueue(b);
            }
            repeat = true;
            dataWaiting = false;
        }

        private void BuildFrame()
        {
            var status = 0xC00000 | (registers[8] & 0x1F) << 15 | (registers[11] & 0x03) << 13;
            frame[0] = (byte)(status >> 16);
            frame[1] = (byte)(status >> 8);
            frame[2] = (byte)status;
            for(var ch = 0; ch < channels; ch++)
            {
                var code = Code(ch);
                frame[3 + 3 * ch] = (byte)(code >> 16);
                frame[4 + 3 * ch] = (byte)(code >> 8);
                frame[5 + 3 * ch] = (byte)code;
            }
        }

        private int Code(int ch)
        {
            var set = registers[4 + ch];
            if((set & 0x80) != 0)
            {
                return 0;                                               // powered down
            }
            var gain = Gains[Math.Min(6, set >> 4 & 7)];
            var reference = (registers[2] & 0x10) != 0 ? 4.033 : 2.42;
            double vin;
            switch(set & 0x0F)
            {
            case 0x0:
                vin = ch == 0 ? Channel1 : Channel2;
                break;
            case 0x3:
                vin = ch == 0 ? AnalogSupply / 2 : DigitalSupply / 4;
                break;
            case 0x4:
                vin = 0.1453 + (Temperature - 25) * 490e-6;
                break;
            case 0x5:
                var amplitude = (registers[2] & 0x02) != 0 ? reference / 2400 : 0;
                var square = (registers[2] & 0x01) != 0 && Math.Floor(Now * 2) % 2 == 1;
                vin = square ? -amplitude : amplitude;
                break;
            default:
                vin = 0;
                break;
            }
            var code = Math.Round(vin * gain / reference * 8388607);
            return (int)Math.Max(-8388608, Math.Min(8388607, code)) & 0xFFFFFF;
        }

        private void SetDrdy(bool high)
        {
            drdy = high;
            Interrupt.Set(high);
        }

        private int Oversampling => 1024 >> Math.Min(6, registers[1] & 7);

        private int Settling => SettlingTimes[Math.Min(6, registers[1] & 7)];

        private const double TMod = 4 / 512e3;                          // tMOD = 4 tCLK, fCLK = 512 kHz, CLK_DIV = 0

        private readonly int id, channels;
        private readonly byte[] registers = new byte[RegisterCount];
        private readonly Queue<byte> output = new Queue<byte>();
        private byte[] frame = new byte[9];
        private bool drdy, continuousRead, dataWaiting, repeat, running, stopAfterThis, restartFilter, standby, startPin, resetPin = true;
        private int writeAt, writeLeft, registerAt, second, generation;

        private const int RegisterCount = 12;
        private static readonly int[] Gains = { 6, 1, 2, 3, 4, 8, 12 };
        private static readonly int[] SettlingTimes = { 4100, 2052, 1028, 516, 260, 132, 68 };  // table 13, tMOD
    }
}
