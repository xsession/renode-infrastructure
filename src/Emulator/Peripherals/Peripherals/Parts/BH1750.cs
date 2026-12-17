//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Sensors;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// ROHM BH1750FVI ambient light sensor, I2C 0x23 (ADDR low) or 0x5C. Opcodes: 00 power down, 01 power on,
    /// 07 reset data, 10/11/13 continuous H/H2/L resolution, 20/21/23 one-time (then power down), 40-47 and
    /// 60-7F the measurement time register MTreg (default 69). A measurement takes 120 ms (H, H2) or 16 ms
    /// (L), scaled by MTreg/69; reading two bytes returns the last result, count = lux·1.2·MTreg/69 (H2: ·2).
    /// </summary>
    [Chip("BH1750", 0x23)]
    public class BH1750 : II2CPeripheral
    {
        public BH1750(IMachine machine)
        {
            this.machine = machine;
            Reset();
        }

        [Measures("lx", 0, 100000)] public double Illuminance { get; set; } = 250.0;

        public void Reset()
        {
            powered = false;
            mode = 0;
            mt = 69;
            result = 0;
            readyAt = double.MaxValue;
        }

        public void Write(byte[] data)
        {
            readIndex = 0;
            foreach(var b in data)
            {
                Command(b);
            }
        }

        public byte[] Read(int count = 1)
        {
            if(readIndex == 0)
            {
                Update();
            }
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                var k = readIndex++;
                r[i] = k == 0 ? (byte)(result >> 8) : k == 1 ? (byte)result : (byte)0xFF;
            }
            return r;
        }

        public void FinishTransmission()
        {
            readIndex = 0;
        }

        private void Command(byte b)
        {
            if((b & 0xF8) == 0x40)
            {
                mt = (mt & 0x1F) | ((b & 7) << 5);
                return;
            }
            if((b & 0xE0) == 0x60)
            {
                mt = (mt & 0xE0) | (b & 0x1F);
                return;
            }
            switch(b)
            {
            case 0x00: powered = false; break;
            case 0x01: powered = true; break;
            case 0x07: if(powered) { result = 0; } break;
            case 0x10: case 0x11: case 0x13: case 0x20: case 0x21: case 0x23:
                powered = true;
                mode = b;
                Start();
                break;
            default: break;
            }
        }

        private void Start()
        {
            var t = ((mode & 3) == 3 ? 0.016 : 0.120) * mt / 69.0;
            readyAt = PartTime.Now(machine) + t;
        }

        private void Update()
        {
            var now = PartTime.Now(machine);
            if(now < readyAt)
            {
                return;
            }
            var count = Illuminance * 1.2 * mt / 69.0;
            if((mode & 3) == 1)
            {
                count *= 2;
            }
            if((mode & 3) == 3)
            {
                count = Math.Floor(count / 4) * 4;  // L resolution: 4 lx steps
            }
            result = (ushort)Math.Max(0, Math.Min(65535, Math.Round(count)));
            if((mode & 0x20) != 0)
            {
                readyAt = double.MaxValue;
                powered = false;
            }
            else
            {
                readyAt = now + ((mode & 3) == 3 ? 0.016 : 0.120) * mt / 69.0;
            }
        }

        private readonly IMachine machine;
        private bool powered;
        private int mode, mt, readIndex;
        private ushort result;
        private double readyAt;
    }
}
