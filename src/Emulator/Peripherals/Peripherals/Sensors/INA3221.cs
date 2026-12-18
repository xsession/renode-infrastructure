//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// TI INA3221: three channels, each a shunt voltage (±163.84 mV, 40 µV) and a bus voltage (0 to 26 V, 8 mV), I2C 0x40 to
    /// 0x43 by the A0 pin (GND, VS, SDA, SCL). Current is set per channel and turned into a shunt voltage through
    /// <c>shunt</c> (Ω; 0.05 as on Adafruit's breakout, whose library assumes it).
    /// <list type="bullet">
    /// <item>16-bit registers behind a pointer, high byte first. 00 configuration (reset 0x7127; bit 15 resets, 14..12 the
    /// channels, 11..9 averages 1..1024, 8..6 bus and 5..3 shunt conversion time 140 µs..8.244 ms, 2..0 mode); 01..06 shunt
    /// and bus voltage of channel 1, 2, 3 (12 bits and a sign in 15..3); 07..0C critical and warning limit per channel
    /// (reset 0x7FF8); 0D shunt-voltage sum (15..1), 0E sum limit (0x7FFE); 0F mask/enable (0x0002); 10, 11 power-valid
    /// limits (0x2710, 0x2328); FE manufacturer 0x5449, FF die 0x3220.</item>
    /// <item>Modes 5..7 convert continuously, 1..3 once after the configuration is written, 0 and 4 power down. A cycle is the
    /// enabled channels in turn, each shunt and/or bus as the mode says, each conversion time times the averages; the values
    /// of all channels are latched at its end, when CVRF (bit 0 of 0F) is set.</item>
    /// <item>Mask/enable: SCC 14..12 pick the channels of the sum, WEN 11 and CEN 10 latch the warning and critical pins, CF1..3
    /// in 9..7, SF in 6, WF1..3 in 5..3. A shunt value above its critical limit sets CF and pulls <see cref="Critical"/> low;
    /// above the warning limit WF and <see cref="Warning"/> (<see cref="SensorChip.Interrupt"/> is not used). The sum above
    /// its limit sets SF and pulls <see cref="Critical"/> low. Reading 0F clears the flags and CVRF; writing the configuration
    /// clears CVRF. Transparent pins follow every cycle, latched ones stay until 0F is read.</item>
    /// </list>
    /// Not modelled: the power-valid output and PVF (bit 2 reads 0) and the timing-control output (TCF keeps its reset value 1).
    /// Both critical and warning limits are compared with the latched (averaged) value: the data sheet compares the critical
    /// limit with every single conversion, which needs the samples between, and those are not modelled.
    /// </summary>
    [Chip("INA3221", 0x40)]
    public class INA3221 : WordChip
    {
        public INA3221(IMachine machine, double shunt = 0.05) : base(machine)
        {
            Shunt = shunt;
            Warning = new GPIO();
            Critical = new GPIO();
            Reset();
        }

        [Measures("V", 0, 26)] public double BusVoltage1 { get; set; } = 5;
        [Measures("A", -3.2, 3.2)] public double Current1 { get; set; } = 0.1;
        [Measures("V", 0, 26)] public double BusVoltage2 { get; set; } = 3.3;
        [Measures("A", -3.2, 3.2)] public double Current2 { get; set; } = 0.05;
        [Measures("V", 0, 26)] public double BusVoltage3 { get; set; } = 12;
        [Measures("A", -3.2, 3.2)] public double Current3 { get; set; } = 0.2;

        public double Shunt { get; set; }

        /// <summary>The warning alert pin, open drain, active low.</summary>
        public GPIO Warning { get; }

        /// <summary>The critical alert pin, open drain, active low.</summary>
        public GPIO Critical { get; }

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Registers[Config] = 0x7127;
            for(var limit = 0x07; limit <= 0x0C; limit++)
            {
                Registers[limit] = 0x7FF8;
            }
            Registers[SumLimit] = 0x7FFE;
            Registers[MaskEnable] = TimingControlFlag;
            Registers[0x10] = 0x2710;
            Registers[0x11] = 0x2328;
            Registers[0xFE] = 0x5449;
            Registers[0xFF] = 0x3220;
            warningActive = criticalActive = false;
            Start();
        }

        protected override int ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == MaskEnable)
            {
                Registers[MaskEnable] &= ~(FlagBits | ConversionReady);
                warningActive = criticalActive = false;
                ShowPins();
            }
            return value;
        }

        protected override void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case Config:
                if((value & 0x8000) != 0)
                {
                    Reset();
                    return;
                }
                Registers[Config] = value;
                Registers[MaskEnable] &= ~ConversionReady;
                Start();
                break;
            case MaskEnable:
                Registers[MaskEnable] = (Registers[MaskEnable] & ~0x7C00) | (value & 0x7C00);
                ShowPins();
                break;
            case 0x07: case 0x08: case 0x09: case 0x0A: case 0x0B: case 0x0C:
                Registers[register] = value & 0xFFF8;
                break;
            case SumLimit:
                Registers[SumLimit] = value & 0xFFFE;
                break;
            case 0x10: case 0x11:
                Registers[register] = value & 0xFFF8;
                break;
            default:
                this.Log(LogLevel.Debug, "Write to read-only register 0x{0:X2} ignored", register);
                break;
            }
        }

        protected override void Sample()
        {
            var mode = Registers[Config] & 7;
            var currents = new[] { Current1, Current2, Current3 };
            var buses = new[] { BusVoltage1, BusVoltage2, BusVoltage3 };
            var sum = 0;
            var flags = 0;
            for(var channel = 0; channel < 3; channel++)
            {
                if((Registers[Config] & (0x4000 >> channel)) == 0)
                {
                    continue;
                }
                if((mode & 1) != 0)
                {
                    var shunt = Signed(currents[channel] * Shunt / ShuntLsb, 13);
                    Registers[1 + 2 * channel] = shunt << 3 & 0xFFFF;
                }
                if((mode & 2) != 0)
                {
                    Registers[2 + 2 * channel] = Signed(buses[channel] / BusLsb, 13) << 3 & 0xFFFF;
                }
                var raw = (short)Registers[1 + 2 * channel];
                if(raw > (short)Registers[0x07 + 2 * channel])
                {
                    flags |= 0x200 >> channel;                  // CF1..CF3
                }
                if(raw > (short)Registers[0x08 + 2 * channel])
                {
                    flags |= 0x20 >> channel;                   // WF1..WF3
                }
                if((Registers[MaskEnable] & (0x4000 >> channel)) != 0)
                {
                    sum += raw >> 3;
                }
            }
            Registers[ShuntSum] = Signed(sum, 15) << 1 & 0xFFFF;
            if((short)Registers[ShuntSum] > (short)Registers[SumLimit])
            {
                flags |= 0x40;                                  // SF
            }
            var latchCritical = (Registers[MaskEnable] & 0x400) != 0;
            var latchWarning = (Registers[MaskEnable] & 0x800) != 0;
            var keep = Registers[MaskEnable] & FlagBits;
            Registers[MaskEnable] = (Registers[MaskEnable] & ~FlagBits) | flags | keep & (latchCritical ? 0x3C0 : 0) | keep & (latchWarning ? 0x38 : 0) | ConversionReady;
            var critical = (flags & 0x3C0) != 0;
            var warning = (flags & 0x38) != 0;
            criticalActive = critical || latchCritical && criticalActive;
            warningActive = warning || latchWarning && warningActive;
            ShowPins();
        }

        private void Start()
        {
            var mode = Registers[Config] & 7;
            var channels = (Registers[Config] >> 12 & 1) + (Registers[Config] >> 13 & 1) + (Registers[Config] >> 14 & 1);
            if((mode & 3) == 0 || channels == 0)
            {
                StopSampling();
                return;
            }
            var averages = Averages[Registers[Config] >> 9 & 7];
            var each = ((mode & 1) != 0 ? Times[Registers[Config] >> 3 & 7] : 0) + ((mode & 2) != 0 ? Times[Registers[Config] >> 6 & 7] : 0);
            var cycle = channels * each * averages;
            if((mode & 4) != 0)
            {
                Continuous(cycle);
            }
            else
            {
                Single(cycle);
            }
        }

        private void ShowPins()
        {
            Warning.Set(!warningActive);
            Critical.Set(!criticalActive);
        }

        private bool warningActive, criticalActive;

        private const int Config = 0x00;
        private const int ShuntSum = 0x0D;
        private const int SumLimit = 0x0E;
        private const int MaskEnable = 0x0F;
        private const int ConversionReady = 0x0001;
        private const int TimingControlFlag = 0x0002;
        private const int FlagBits = 0x03F8;
        private const double ShuntLsb = 40e-6;
        private const double BusLsb = 8e-3;

        private static readonly double[] Times = { 140e-6, 204e-6, 332e-6, 588e-6, 1100e-6, 2116e-6, 4156e-6, 8244e-6 };
        private static readonly int[] Averages = { 1, 4, 16, 64, 128, 256, 512, 1024 };
    }
}
