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
    /// Maxim MAX17043 fuel gauge for one Li+ cell, I2C 0x36: cell voltage and state of charge.
    /// <list type="bullet">
    /// <item>16-bit registers at even addresses, high byte first; a read goes on to the next one. 02 VCELL (12 bits in 15..4,
    /// 1.25 mV), 04 SOC (high byte %, low byte 1/256 %), 06 MODE (writing 0x4000 quick-starts), 08 VERSION, 0C CONFIG (reset
    /// 0x971C: RCOMP 15..8, SLEEP 7, ALRT 5, ATHD 4..0 = 32 - threshold %), FE COMMAND (0x5400 resets).</item>
    /// <item>VCELL averages 125 ms after power-on or a quick-start, then 500 ms per update; SOC is updated with it. SLEEP stops
    /// the updates; after a wake the first comes 500 ms later.</item>
    /// <item>When SOC falls below the threshold, ALRT is set and <see cref="SensorChip.Interrupt"/> (ALRT, open drain, active
    /// low) is pulled low until the firmware clears ALRT. The alert is on at power-on, so a low cell alerts with the first
    /// update.</item>
    /// </list>
    /// The state of charge is set, not computed by ModelGauge from the voltage. VERSION reads 0x0003, what SparkFun's library
    /// expects; the data sheet does not give it. Write-only registers read 0x0000 (not stated). Not modelled: the QSTRT pin,
    /// RCOMP's effect.
    /// </summary>
    [Chip("MAX17043", 0x36)]
    public class MAX17043 : WordChip
    {
        public MAX17043(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("V", 2.5, 4.5)] public double Voltage { get; set; } = 3.9;
        [Measures("%", 0, 100)] public double StateOfCharge { get; set; } = 80;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Registers[Version] = 0x0003;
            Registers[Config] = 0x971C;
            above = true;
            QuickStart();
            ShowPin();
        }

        protected override int Next(int register) => register + 2 & 0xFE;

        protected override int ReadRegister(int register) => register == Mode || register == CommandRegister ? 0 : Registers[register & 0xFE];

        protected override void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case Mode:
                if(value == 0x4000)
                {
                    above = true;
                    QuickStart();
                }
                break;
            case Config:
                var wasAsleep = (Registers[Config] & 0x80) != 0;
                Registers[Config] = value & 0xFFBF;
                var asleep = (value & 0x80) != 0;
                if(asleep && !wasAsleep)
                {
                    StopSampling();
                }
                else if(!asleep && wasAsleep)
                {
                    Single(UpdatePeriod);
                }
                ShowPin();
                break;
            case CommandRegister:
                if(value == 0x5400)
                {
                    Reset();
                }
                break;
            default:
                this.Log(LogLevel.Debug, "Write to read-only register 0x{0:X2} ignored", register);
                break;
            }
        }

        protected override void Sample()
        {
            Registers[VCell] = Unsigned(Voltage / 1.25e-3, 12) << 4;
            var soc = Unsigned(StateOfCharge * 256, 16);
            Registers[Soc] = soc;
            var threshold = 32 - (Registers[Config] & 0x1F);
            var below = soc < threshold * 256;
            if(below && above)
            {
                Registers[Config] |= 0x20;
            }
            above = !below;
            ShowPin();
            if(Period == 0)
            {
                Continuous(UpdatePeriod);
            }
        }

        private void QuickStart()
        {
            Single(First);
        }

        private void ShowPin()
        {
            Interrupt.Set((Registers[Config] & 0x20) == 0);
        }

        private bool above;

        private const int VCell = 0x02;
        private const int Soc = 0x04;
        private const int Mode = 0x06;
        private const int Version = 0x08;
        private const int Config = 0x0C;
        private const int CommandRegister = 0xFE;
        private const double First = 0.125;
        private const double UpdatePeriod = 0.5;
    }
}
