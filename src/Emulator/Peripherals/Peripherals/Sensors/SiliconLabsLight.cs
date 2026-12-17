//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Silicon Labs Si1145 UV index, ambient light and proximity sensor, I2C 0x60. Registers: 00 PART_ID (45), 01 REV_ID,
    /// 02 SEQ_ID (08), 03 INT_CFG, 04 IRQ_ENABLE, 07 HW_KEY (17 has to be written), 08-09 MEAS_RATE, 0F-10 LED currents,
    /// 13-16 UCOEF, 17 PARAM_WR, 18 COMMAND, 20 RESPONSE, 21 IRQ_STATUS (write 1 clears), 22-2D visible, infrared, PS1-3,
    /// UV index x 100 (low byte first), 2E PARAM_RD, 30 CHIP_STAT. The parameter RAM (CHLIST, gains, ranges, ...) is
    /// reached with PARAM_QUERY and PARAM_SET.
    /// <para>Sunlight: 0.282 visible and 2.44 infrared (small diode; 14.07 large diode) counts per lux at gain 0 (data
    /// sheet), doubled per gain step, divided by 14.5 in the high range, plus a dark offset of 256 counts (application
    /// notes; not in this sheet). The UV index is given directly (the chip's own computation from UCOEF is not
    /// modelled). <see cref="ProximityCounts"/> is the PS value of a channel whose LED is LED1, whatever the current: the
    /// sheet has only curves; a channel without an LED reads the offset. A forced measurement takes 0.66 ms; autonomous
    /// ones come every MEAS_RATE x 31.25 us. Not modelled: GET_CAL (the registers keep their values), BUSADDR, the AUX
    /// temperature and voltage, the 17-bit alignment options.</para>
    /// </summary>
    [Chip("SI1145", 0x60)]
    public class SI1145 : RegisterChip
    {
        public SI1145(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 120000)] public double Illuminance { get; set; } = 250.0;
        [Measures("UVI", 0, 15)] public double UltravioletIndex { get; set; } = 3.0;
        [Measures("counts", 0, 65000)] public double ProximityCounts { get; set; } = 300.0;

        protected override bool InterruptUsed => Bit(0x03, 0);

        protected override void PowerOn()
        {
            Registers[0x00] = 0x45;
            Registers[0x02] = 0x08;
            Registers[0x30] = 0x01;
            Array.Clear(parameters, 0, parameters.Length);
            parameters[0x02] = 0x21;
            parameters[0x03] = 0x04;
            parameters[0x07] = parameters[0x08] = parameters[0x09] = 0x03;
            parameters[0x0A] = 0x70;
            parameters[0x0C] = 0x04;
            parameters[0x0F] = 0x65;
            parameters[0x10] = 0x70;
            parameters[0x13] = 0x40;
            parameters[0x1D] = 0x70;
            autoLight = autoProximity = false;
            forced = 0;
            Interrupt.Set(true);
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case 0x03: case 0x04: case 0x07: case 0x08: case 0x09: case 0x0F: case 0x10: case 0x13: case 0x14: case 0x15: case 0x16: case 0x17:
                Registers[register] = value;
                break;
            case 0x21:
                Registers[0x21] &= (byte)~value;
                Pin();
                break;
            case COMMAND:
                Command(value);
                break;
            }
        }

        protected override void Sample()
        {
            if(forced != 0)
            {
                Measure(forced);
                forced = 0;
            }
            else
            {
                Measure((autoLight ? 2 : 0) | (autoProximity ? 1 : 0));
            }
            Plan();
        }

        private void Command(byte value)
        {
            if(value == 0x01)
            {
                Reset();
                return;
            }
            if(value == 0x00)
            {
                Registers[RESPONSE] = 0;
                return;
            }
            if(Registers[0x07] != 0x17)
            {
                return;                                                 // without the key the sequencer does nothing
            }
            var known = true;
            switch(value >> 5)
            {
            case 4:
                Registers[0x2E] = parameters[value & 0x1F];
                break;
            case 5:
                parameters[value & 0x1F] = Registers[0x17];
                Registers[0x2E] = Registers[0x17];
                break;
            case 0:
                switch(value)
                {
                case 0x05: case 0x06: case 0x07:
                    forced = value == 0x05 ? 1 : value == 0x06 ? 2 : 3;
                    StopSampling();
                    Single(0.00066);
                    break;
                case 0x09: autoProximity = false; break;
                case 0x0A: autoLight = false; break;
                case 0x0B: autoProximity = autoLight = false; break;
                case 0x0D: autoProximity = true; break;
                case 0x0E: autoLight = true; break;
                case 0x0F: autoProximity = autoLight = true; break;
                default: known = false; break;
                }
                if(value >= 0x09 && value <= 0x0F && forced == 0)
                {
                    Plan();
                }
                break;
            default:
                known = value == 0x12;
                break;
            }
            if(!known)
            {
                Registers[RESPONSE] = 0x80;
            }
            else if((Registers[RESPONSE] & 0xF0) == 0)
            {
                Registers[RESPONSE] = (byte)(Registers[RESPONSE] + 1 & 0x0F);
            }
        }

        private void Plan()
        {
            var rate = Registers[0x08] | Registers[0x09] << 8;
            if((autoLight || autoProximity) && rate != 0)
            {
                Single(rate * 31.25e-6);
            }
        }

        private void Measure(int what)
        {
            var list = parameters[0x01];
            if((what & 2) != 0)
            {
                if((list & 0x10) != 0)
                {
                    Little(0x22, Channel(256 + Illuminance * 0.282 * Gain(0x11, 0x12), 0x8C));
                }
                if((list & 0x20) != 0)
                {
                    var large = parameters[0x0E] == 0x03;
                    Little(0x24, Channel(256 + Illuminance * (large ? 14.07 : 2.44) * Gain(0x1E, 0x1F), 0x8D));
                }
                if((list & 0xC0) != 0)
                {
                    Little(0x2C, (list & 0x80) != 0 ? Unsigned(UltravioletIndex * 100, 16) : 0);
                }
                if((list & 0xB0) != 0)
                {
                    Put(0x21, 0, true);
                }
            }
            if((what & 1) != 0)
            {
                for(var i = 0; i < 3; i++)
                {
                    if((list & 1 << i) == 0)
                    {
                        continue;
                    }
                    var leds = i == 2 ? parameters[0x03] & 7 : parameters[0x02] >> 4 * i & 7;
                    Little(0x26 + 2 * i, Channel((leds & 1) != 0 ? ProximityCounts : 256, 0x88 + i));
                    Put(0x21, 2 + i, true);
                }
            }
            Pin();
        }

        private int Channel(double value, int overflow)
        {
            if(value < 65535)
            {
                return Unsigned(value, 16);
            }
            Registers[RESPONSE] = (byte)overflow;
            return 0xFFFF;
        }

        private double Gain(int gain, int misc) => (1 << (parameters[gain] & 7)) / ((parameters[misc] & 0x20) != 0 ? 14.5 : 1);

        private void Pin()
        {
            Interrupt.Set(!(Bit(0x03, 0) && (Registers[0x21] & Registers[0x04] & 0x1D) != 0));
        }

        private readonly byte[] parameters = new byte[32];
        private bool autoLight, autoProximity;
        private int forced;

        private const int COMMAND = 0x18, RESPONSE = 0x20;
    }
}
