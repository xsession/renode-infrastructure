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
    /// PixArt PAJ7620U2 gesture sensor, I2C 0x73, 8-bit registers in two banks: writing 0 or 1 to 0xEF (in either bank)
    /// selects the bank.
    /// <list type="bullet">
    /// <item>After power-on the chip sleeps; the first access (the slave ID) wakes it and is not acknowledged (modelled as writes
    /// that are ignored and reads of 0xFF); from the next access on, bank 0 0x00 reads 0x20 (the data sheet's sign that the
    /// wake-up is over) and 0x01 reads 0x76 (part ID). Bank 0 0x03 = 1 suspends it again (wake-up as at power-on).</item>
    /// <item>Bank 1 0x72 bit 0 enables it; the init sequence of the data sheet writes 1 there. Enabled, it takes a frame 120 times
    /// a second and reports the object's brightness (bank 0 0xB0, 0-255) and size (0xB1 low, 0xB2 bits 3:0 high, up to 900).</item>
    /// <item>Gestures set the flags of bank 0 0x43 (bit 0 up, 1 down, 2 left, 3 right, 4 forward, 5 backward, 6 clockwise,
    /// 7 counter-clockwise) and 0x44 (bit 0 wave); reading a flag register clears it. INT (open drain, active low) is low while
    /// a flag is set whose bit is enabled in 0x41 (for 0x43) or 0x42 (for 0x44); both are 0xFF after reset, the init sequence
    /// writes 0x42 = 0x01.</item>
    /// </list>
    /// <see cref="Gesture"/> makes one (names as the flags: "up", "down", "left", "right", "forward", "backward", "clockwise",
    /// "counterclockwise", "wave"); it is seen only while the chip is awake and enabled.
    /// Reset values from the data sheet's register map: bank 0 0x41/0x42 = 0xFF, 0x69 = 0xC8, 0x6A = 0x40; bank 1 0x44 = 0xA0,
    /// 0x67-0x6E = 68 01 D0 02 B0 04 60 09, 0x72 = 0. The part ID 0x76 is not in the data sheet; it comes from the drivers
    /// (RevEng PAJ7620, Zephyr). Not stated, and so chosen here: how long the wake-up takes (it is over at the end of the access
    /// that woke the chip), the bank after power-on (0). Not modelled: the gesture state machine (S1/S2 standby, idle times,
    /// gaming mode at 240 Hz), the cursor and proximity modes, the polarity and auto-clean bits of 0x40, the other registers'
    /// meaning (they keep what is written).
    /// </summary>
    [Chip("PAJ7620", 0x73)]
    public class PAJ7620 : RegisterChip
    {
        public PAJ7620(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("", 0, 255)] public double ObjectBrightness { get; set; }

        [Measures("", 0, 900)] public double ObjectSize { get; set; }

        public bool Awake => awake;

        public bool Enabled => bank1[0x72] % 2 == 1;

        /// <summary>The gestures recognised so far.</summary>
        public int Gestures { get; private set; }

        public void Gesture(string name)
        {
            var index = Array.IndexOf(Names, name.ToLowerInvariant().Replace("-", "").Replace("_", "").Replace(" ", ""));
            if(index < 0)
            {
                index = name.ToLowerInvariant() == "anticlockwise" ? 7 : -1;
            }
            if(index < 0)
            {
                throw new ArgumentException($"No gesture {name}; one of {string.Join(", ", Names)}");
            }
            if(!awake || !Enabled)
            {
                this.Log(LogLevel.Warning, "Gesture {0} not seen: the chip is {1}", name, awake ? "disabled" : "asleep");
                return;
            }
            if(index < 8)
            {
                Registers[0x43] |= (byte)(1 << index);
            }
            else
            {
                Registers[0x44] |= 1;
            }
            Gestures++;
            SetPin();
        }

        public override void Write(byte[] data)
        {
            if(!awake)
            {
                waking = true;                                          // not acknowledged
                return;
            }
            base.Write(data);
        }

        public override byte[] Read(int count = 1)
        {
            if(!awake)
            {
                waking = true;
                var nothing = new byte[count];
                for(var i = 0; i < count; i++)
                {
                    nothing[i] = 0xFF;
                }
                return nothing;
            }
            return base.Read(count);
        }

        public override void FinishTransmission()
        {
            base.FinishTransmission();
            if(waking)
            {
                waking = false;
                awake = true;
            }
            if(suspending)
            {
                suspending = false;
                awake = false;
                StopSampling();
            }
        }

        protected override byte ReadRegister(int register)
        {
            if(register == 0xEF)
            {
                return (byte)bank;
            }
            if(bank == 1)
            {
                return bank1[register];
            }
            var value = Registers[register];
            if(register == 0x43 || register == 0x44)
            {
                Registers[register] = 0;                                // cleared by reading
                SetPin();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == 0xEF)
            {
                bank = value & 1;
                return;
            }
            if(bank == 1)
            {
                bank1[register] = value;
                if(register == 0x72)
                {
                    if(Enabled)
                    {
                        Continuous(FramePeriod);
                    }
                    else
                    {
                        StopSampling();
                    }
                }
                return;
            }
            switch(register)
            {
            case 0x00:
            case 0x01:
            case 0x43:
            case 0x44:
            case 0x45:
            case 0xB0:
            case 0xB1:
            case 0xB2:
                return;                                                 // read only
            case 0x03:
                if((value & 1) != 0)
                {
                    suspending = true;                                  // after this access
                }
                return;
            case 0x41:
            case 0x42:
                Registers[register] = value;
                SetPin();
                return;
            default:
                Registers[register] = value;
                return;
            }
        }

        protected override void PowerOn()
        {
            Array.Clear(bank1, 0, bank1.Length);
            bank = 0;
            awake = waking = suspending = false;
            Gestures = 0;
            Registers[0x00] = 0x20;
            Registers[0x01] = 0x76;
            Registers[0x41] = 0xFF;
            Registers[0x42] = 0xFF;
            Registers[0x69] = 0xC8;
            Registers[0x6A] = 0x40;
            bank1[0x44] = 0xA0;
            byte[] idle = { 0x68, 0x01, 0xD0, 0x02, 0xB0, 0x04, 0x60, 0x09 };
            Array.Copy(idle, 0, bank1, 0x67, idle.Length);
            SetPin();
        }

        protected override void Sample()
        {
            Registers[0xB0] = (byte)Unsigned(ObjectBrightness, 8);
            var size = Clamp(ObjectSize, 0, 900);
            Registers[0xB1] = (byte)size;
            Registers[0xB2] = (byte)(size >> 8);
        }

        private void SetPin()
        {
            var active = (Registers[0x43] & Registers[0x41]) != 0 || (Registers[0x44] & Registers[0x42] & 1) != 0;
            Interrupt.Set(!active);
        }

        private readonly byte[] bank1 = new byte[256];
        private int bank;
        private bool awake, waking, suspending;

        private const double FramePeriod = 1.0 / 120;                   // the gesture update rate in the normal mode

        private static readonly string[] Names = { "up", "down", "left", "right", "forward", "backward", "clockwise", "counterclockwise", "wave" };
    }
}
