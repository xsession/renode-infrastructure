//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TI INA219 current/power monitor (I2C 0x40-0x4F; Adafruit breakout 0.1 Ω shunt). 16-bit big-endian
    /// registers behind a pointer: 0 configuration (reset 0x399F; bit 15 resets), 1 shunt voltage (10 µV LSB,
    /// clipped by the PGA range), 2 bus voltage (bits 15:3, 4 mV LSB; CNVR bit 1, OVF bit 0), 3 power
    /// (20·current LSB), 4 current (shunt · calibration / 4096), 5 calibration. The measured quantities are
    /// <see cref="BusVoltage"/> (V) and <see cref="Current"/> (A) through <see cref="Shunt"/> (Ω).
    /// </summary>
    public class INA219 : II2CPeripheral
    {
        public INA219(IMachine machine, double shunt = 0.1)
        {
            Shunt = shunt;
            Reset();
        }

        public double BusVoltage { get; set; } = 5.0;
        public double Current { get; set; } = 0.1;
        public double Shunt { get; set; }

        public void Reset()
        {
            config = 0x399F;
            calibration = 0;
            pointer = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            readIndex = 0;
            if(data.Length >= 3)
            {
                var v = (ushort)((data[1] << 8) | data[2]);
                if(pointer == 0)
                {
                    if((v & 0x8000) != 0)
                    {
                        Reset();
                    }
                    else
                    {
                        config = v;
                    }
                }
                else if(pointer == 5)
                {
                    calibration = (ushort)(v & 0xFFFE);
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            // the master may read byte by byte: MSB, LSB, then the register repeats
            var v = Register(pointer);
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = (readIndex++ % 2) == 0 ? (byte)(v >> 8) : (byte)v;
            }
            return r;
        }

        public void FinishTransmission()
        {
            readIndex = 0;
        }

        private short ShuntRaw()
        {
            var pga = (config >> 11) & 3;
            var range = 0.04 * (1 << pga);
            var vs = Math.Max(-range, Math.Min(range, Current * Shunt));
            return (short)Math.Round(vs / 10e-6);
        }

        private ushort Register(int p)
        {
            switch(p)
            {
            case 0: return config;
            case 1: return (ushort)ShuntRaw();
            case 2:
            {
                var mv = (int)Math.Round(Math.Max(0, Math.Min(32.76, BusVoltage)) / 0.004);
                var ovf = Math.Abs(Current * Shunt) > 0.04 * (1 << ((config >> 11) & 3)) ? 1 : 0;
                return (ushort)((mv << 3) | 0x02 | ovf);
            }
            case 3:
            {
                var current = CurrentRaw();
                var bus = (Register(2) >> 3);
                return (ushort)Math.Abs(current * bus / 5000);
            }
            case 4: return (ushort)CurrentRaw();
            case 5: return calibration;
            default: return 0;
            }
        }

        private short CurrentRaw()
        {
            return (short)Math.Max(short.MinValue, Math.Min(short.MaxValue, (long)ShuntRaw() * calibration / 4096));
        }

        private ushort config, calibration;
        private byte pointer;
        private int readIndex;
    }
}
