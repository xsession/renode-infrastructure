//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Touch side of the AXS15231B (I2C address 0x3B, one finger), as Espressif's esp_lcd_axs15231b reads it
    /// (touch_axs15231b_read_data, ESP_LCD_TOUCH_IO_I2C_AXS15231B_ADDRESS): the host writes the 11-byte read command
    /// B5 AB A5 5A 00 00 LH LL 00 00 00 (LH:LL = the number of bytes it will read, 8 for one point), then reads them:
    /// byte 0 gesture, 1 number of points, 2 event (bits 7:6) and X[11:8] (bits 3:0), 3 X[7:0], 4 Y[11:8] (bits 3:0),
    /// 5 Y[7:0], then 0. A read without that command (or after a different one) gives zeros.
    /// <see cref="Interrupt"/> is INT, high at rest, pulsed low for <see cref="PulseMs"/> ms when a finger comes down, at
    /// every 10 ms while it stays and when it lifts (the driver waits for a falling edge). GPIO input 0 is the reset line
    /// (low holds the touch side in reset).
    /// Not in any source found, so chosen here: the event codes (0 down, 2 contact, 1 lift - the CST8xx / FocalTech
    /// convention), the gesture byte (always 0), the pulse length and report period, and that the point count drops to 0
    /// after a lift.
    /// </summary>
    public class AXS15231BTouch : II2CPeripheral, IGPIOReceiver
    {
        public AXS15231BTouch(IMachine machine)
        {
            this.machine = machine;
            Interrupt = new GPIO();
            Reset();
        }

        public GPIO Interrupt { get; }

        public bool Touched { get; private set; }

        public int X { get; private set; }

        public int Y { get; private set; }

        public int Reads { get; private set; }

        public double PulseMs { get; set; } = 1;

        public void Reset()
        {
            Touched = false;
            X = Y = 0;
            Reads = 0;
            command.Clear();
            armed = false;
            inReset = false;
            generation++;
            evt = EventUp;
            Interrupt.Set(true);
        }

        public void Touch(int x, int y)
        {
            if(inReset)
            {
                return;
            }
            var down = !Touched;
            Touched = true;
            X = x;
            Y = y;
            evt = down ? EventDown : EventContact;
            Pulse();
            if(down)
            {
                var g = ++generation;
                Action tick = null;
                tick = () =>
                {
                    if(g != generation || !Touched)
                    {
                        return;
                    }
                    evt = EventContact;
                    Pulse();
                    PartTime.After(machine, 0.010, tick);
                };
                PartTime.After(machine, 0.010, tick);
            }
        }

        public void Lift()
        {
            if(!Touched)
            {
                return;
            }
            Touched = false;
            generation++;
            evt = EventUp;
            Pulse();
        }

        /// <summary>A tap: down at (x, y), lifted 50 ms later.</summary>
        public void Tap(int x, int y)
        {
            Touch(x, y);
            PartTime.After(machine, 0.050, () => Lift());
        }

        public void Write(byte[] data)
        {
            foreach(var b in data)
            {
                command.Add(b);
            }
            armed = command.Count >= 4 && command[0] == 0xB5 && command[1] == 0xAB && command[2] == 0xA5 && command[3] == 0x5A;
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            if(!armed || inReset)
            {
                return r;
            }
            Reads++;
            var record = new byte[]
            {
                0,
                (byte)(Touched ? 1 : 0),
                (byte)(evt << 6 | (X >> 8) & 0x0F),
                (byte)X,
                (byte)((Y >> 8) & 0x0F),
                (byte)Y,
            };
            Array.Copy(record, r, Math.Min(count, record.Length));
            return r;
        }

        public void FinishTransmission()
        {
            if(command.Count > 0 && !armed)
            {
                command.Clear();
            }
            else if(armed && command.Count >= 11)
            {
                command.Clear();    // keep armed for the read that follows
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            if(!value)
            {
                Reset();
                inReset = true;
            }
            else
            {
                inReset = false;
            }
        }

        private void Pulse()
        {
            Interrupt.Set(false);
            PartTime.After(machine, PulseMs / 1000.0, () => Interrupt.Set(true));
        }

        private const int EventDown = 0, EventUp = 1, EventContact = 2;

        private readonly IMachine machine;
        private readonly List<byte> command = new List<byte>();
        private bool armed, inReset;
        private int evt, generation;
    }
}
