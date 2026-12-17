//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Maxim MAX30100 pulse oximeter and heart-rate sensor (I2C 0x57).
    /// <list type="bullet">
    /// <item>06: shutdown (bit 7), reset (bit 6, clears by itself), one temperature reading (bit 3, clears after 29 ms), mode 2 heart rate
    /// (infrared only), 3 SpO2 (red and infrared).</item>
    /// <item>07: rate (50 to 1000 samples a second) and pulse width (13 to 16 bits); 09 the currents of the LEDs.</item>
    /// <item>A sample goes into a FIFO of 16: 4 bytes, infrared then red, high byte first, aligned to the left. 05 reads it without moving
    /// the address; 02 writes, 03 counts lost samples, 04 reads. A full FIFO drops new samples.</item>
    /// <item>00 status: almost full, temperature, heart rate, SpO2 data, power ready; reading it clears it, reading 05 the data bits.
    /// INT is low while a bit enabled in 01 (power ready always) is set. 16 and 17 the temperature in 1/16 degC, FF = 11.</item>
    /// </list>
    /// <see cref="Red"/> and <see cref="IR"/> are counts of 16 bits with a finger at the currents the firmware chose, with a pulse at
    /// <see cref="HeartRate"/> beats a minute of <see cref="Perfusion"/> (alternating part over the steady one). A current of 0 gives 0.
    /// Not modelled: the effect of the currents and pulse widths on the counts, ambient light, the limit of the rate by the pulse width.
    /// </summary>
    [Chip("MAX30100", 0x57)]
    public class MAX30100 : RegisterChip
    {
        public MAX30100(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("", 1000, 60000)] public double Red { get; set; } = 30000;
        [Measures("", 1000, 60000)] public double IR { get; set; } = 35000;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 31;
        public double HeartRate { get; set; } = 72;
        public double Perfusion { get; set; } = 0.005;

        protected override bool InterruptUsed => true;

        protected override void PowerOn()
        {
            Array.Clear(Registers, 0, Registers.Length);
            Array.Clear(fifo, 0, fifo.Length);
            Registers[0x00] = 0x01;
            Registers[0xFE] = 0x03;
            Registers[0xFF] = 0x11;
            fifoByte = 0;
            temperatureAt = double.MaxValue;
            SetPin();
        }

        protected override int Next(int register) => register == 0x05 || register == 0xFF ? register : register + 1;

        protected override void Sample()
        {
            if(stored == 16)
            {
                Registers[0x03] = (byte)Math.Min(15, Registers[0x03] + 1);
                return;
            }
            var pulse = 1 + Perfusion * Math.Sin(2 * Math.PI * HeartRate / 60 * Now);
            var keep = 0xFFFF << 3 - Bits(0x07, 0, 2) & 0xFFFF;
            var both = Bits(0x06, 0, 3) == 3;
            var slot = Registers[0x02] & 15;
            Store(slot, 0, Bits(0x09, 0, 4) == 0 ? 0 : Unsigned(IR * pulse, 16) & keep);
            Store(slot, 2, !both || Bits(0x09, 4, 4) == 0 ? 0 : Unsigned(Red * pulse, 16) & keep);
            Registers[0x02] = (byte)(slot + 1 & 15);
            stored = Math.Min(16, stored + 1);
            Registers[0x00] |= (byte)(both ? 0x30 : 0x20);
            if(stored == 15)
            {
                Registers[0x00] |= 0x80;
            }
            SetPin();
        }

        private void Store(int slot, int at, int value)
        {
            fifo[slot * 4 + at] = (byte)(value >> 8);
            fifo[slot * 4 + at + 1] = (byte)value;
        }

        protected override byte ReadRegister(int register)
        {
            TemperatureDone();
            switch(register)
            {
            case 0x00:
                var status = Registers[0x00];
                Registers[0x00] = 0;
                SetPin();
                return status;
            case 0x05:
                Registers[0x00] &= 0xCF;
                SetPin();
                if(stored == 0)
                {
                    return 0;
                }
                var value = fifo[(Registers[0x04] & 15) * 4 + fifoByte];
                if(++fifoByte == 4)
                {
                    fifoByte = 0;
                    Registers[0x04] = (byte)(Registers[0x04] + 1 & 15);
                    stored--;
                }
                return value;
            default:
                return Registers[register];
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            TemperatureDone();
            switch(register)
            {
            case 0x00:
            case 0xFE:
            case 0xFF:
                return;
            case 0x02:
            case 0x04:
                Registers[register] = (byte)(value & 15);
                stored = Registers[0x02] - Registers[0x04] & 15;
                fifoByte = 0;
                return;
            case 0x03:
                Registers[register] = (byte)(value & 15);
                return;
            case 0x06:
                if((value & 0x40) != 0)
                {
                    StopSampling();
                    var keep = (value & 0x08) != 0;
                    byte whole = Registers[0x16], part = Registers[0x17];
                    PowerOn();
                    if(keep)
                    {
                        Registers[0x16] = whole;
                        Registers[0x17] = part;
                    }
                    return;
                }
                Registers[0x06] = (byte)(value & 0x8F);
                if((value & 0x08) != 0 && temperatureAt == double.MaxValue)
                {
                    temperatureAt = Now + 0.029;
                }
                if((value & 0x80) != 0)
                {
                    Registers[0x00] = 0;
                    StopSampling();
                }
                else
                {
                    Run();
                }
                SetPin();
                return;
            case 0x07:
                var rate = Registers[0x07] & 0x1C;
                Registers[0x07] = value;
                if((value & 0x1C) != rate)
                {
                    Run();
                }
                return;
            default:
                Registers[register] = value;
                SetPin();
                return;
            }
        }

        private void Run()
        {
            var mode = Bits(0x06, 0, 3);
            if((mode == 2 || mode == 3) && !Bit(0x06, 7))
            {
                var period = 1.0 / Rates[Bits(0x07, 2, 3)];
                if(!Converting || Math.Abs(Period - period) > 1e-9)
                {
                    Continuous(period);
                }
            }
            else
            {
                StopSampling();
            }
        }

        private void TemperatureDone()
        {
            if(Now < temperatureAt)
            {
                return;
            }
            temperatureAt = double.MaxValue;
            var sixteenths = (int)Math.Round(Temperature * 16);
            Registers[0x16] = (byte)(sbyte)Clamp(Math.Floor(sixteenths / 16.0), -128, 127);
            Registers[0x17] = (byte)(sixteenths & 15);
            Registers[0x06] &= 0xF7;
            Registers[0x00] |= 0x40;
            SetPin();
        }

        private void SetPin()
        {
            Interrupt.Set((Registers[0x00] & (Registers[0x01] & 0xF0 | 1)) == 0);
        }

        private readonly byte[] fifo = new byte[64];
        private int fifoByte, stored;
        private double temperatureAt;

        private static readonly double[] Rates = { 50, 100, 167, 200, 400, 600, 800, 1000 };
    }
}
