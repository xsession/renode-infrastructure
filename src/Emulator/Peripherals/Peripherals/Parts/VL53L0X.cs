//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Sensors;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// ST VL53L0X time-of-flight distance sensor (I2C 0x29) as the Pololu and Adafruit libraries drive it.
    /// Register 0xFF selects a bank; bank 0 holds the documented registers: SYSRANGE_START 00 (bit 0 starts a
    /// single measurement and clears when it begins; 0x02 back-to-back continuous mode; reference calibrations
    /// with bits 0x40/0x00), SYSTEM_INTERRUPT_CLEAR 0B, RESULT_INTERRUPT_STATUS 13 (0x07 when a result is ready),
    /// RESULT_RANGE_STATUS 14 with the range in mm at 1E-1F, IDENTIFICATION_MODEL_ID C0 = 0xEE, revision C2.
    /// The SPAD information handshake (0x83 polled, 0x92 count and type) and the stop variable (bank 1, 0x91)
    /// answer as on a real part. A measurement takes <see cref="TimingBudget"/> seconds; the result is
    /// <see cref="Distance"/> in mm (8190 = out of range beyond 2 m).
    /// </summary>
    [Chip("VL53L0X", 0x29)]
    public class VL53L0X : II2CPeripheral
    {
        public VL53L0X(IMachine machine)
        {
            this.machine = machine;
            Reset();
        }

        [Measures("mm", 30, 2000)] public double Distance { get; set; } = 250;
        public double TimingBudget { get; set; } = 0.033;
        public int Measurements { get; private set; }

        public void Reset()
        {
            banks.Clear();
            bank = 0;
            pointer = 0;
            Bank(0)[0xC0] = 0xEE;
            Bank(0)[0xC1] = 0xAA;
            Bank(0)[0xC2] = 0x10;
            Bank(0)[0x89] = 0x00;
            Bank(0)[0x60] = 0x00;
            Bank(1)[0x91] = 0x3C;
            Bank(0)[0x92] = 0x8C;   // reads through bank 7 in the SPAD handshake
            for(var i = 0xB0; i < 0xB6; i++)
            {
                Bank(0)[i] = 0xFF;
            }
            continuous = false;
            readyAt = double.MaxValue;
            generation++;
            Measurements = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(pointer++, data[i]);
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(pointer++);
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private byte[] Bank(int b)
        {
            if(!banks.TryGetValue(b, out var regs))
            {
                regs = new byte[256];
                banks[b] = regs;
            }
            return regs;
        }

        private void WriteRegister(byte reg, byte value)
        {
            if(reg == 0xFF)
            {
                bank = value;
                return;
            }
            if(bank == 0 && reg == 0x00)
            {
                Bank(0)[0] = value;
                if((value & 0x03) != 0)
                {
                    continuous = (value & 0x02) != 0;
                    Start();
                }
                else
                {
                    continuous = false;
                }
                return;
            }
            if(bank == 0 && reg == 0x0B)
            {
                Bank(0)[0x13] = 0;
                if(continuous)
                {
                    Start();
                }
                return;
            }
            Bank(bank)[reg] = value;
        }

        private byte ReadRegister(byte reg)
        {
            if(reg == 0xFF)
            {
                return (byte)bank;
            }
            var now = PartTime.Now(machine);
            if(bank == 0 && now >= readyAt)
            {
                Complete();
            }
            if(reg == 0x83)
            {
                return 0x10;    // SPAD information ready
            }
            if(reg == 0x92)
            {
                return Bank(0)[0x92];
            }
            if(bank == 0 && reg == 0x00)
            {
                // the start bit clears once the measurement has begun
                return (byte)(Bank(0)[0] & ~0x01);
            }
            return Bank(bank)[reg];
        }

        private void Start()
        {
            readyAt = PartTime.Now(machine) + TimingBudget;
        }

        private void Complete()
        {
            readyAt = double.MaxValue;
            var mm = Distance > 2000 || Distance < 0 ? 8190 : (int)Math.Round(Distance);
            var regs = Bank(0);
            regs[0x13] = 0x07;
            regs[0x14] = (byte)(mm == 8190 ? 0x5E : 0x5A);  // device range status: 11 = valid
            regs[0x14 + 10] = (byte)(mm >> 8);
            regs[0x14 + 11] = (byte)mm;
            Measurements++;
        }

        private readonly IMachine machine;
        private readonly Dictionary<int, byte[]> banks = new Dictionary<int, byte[]>();
        private int bank, generation;
        private byte pointer;
        private bool continuous;
        private double readyAt;
    }
}
