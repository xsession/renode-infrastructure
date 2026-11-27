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
    /// TI BQ24195L single-cell Li-Ion charger with power path (I2C 0x6B; the Arduino MKR boards' PMIC). Registers
    /// 00-0A with their reset values: input source control, power-on configuration (CHG_CONFIG), charge current,
    /// pre-charge/termination, charge voltage, termination/timer (watchdog), thermal regulation, misc operation,
    /// system status (08: VBUS from USB host, power good, charge state from <see cref="Charging"/>), fault (09)
    /// and the part revision (0A = 0x23). Writing register 01 bit 7 resets all registers.
    /// </summary>
    public class BQ24195 : II2CPeripheral
    {
        public BQ24195(IMachine machine)
        {
            Reset();
        }

        public bool UsbPower { get; set; } = true;
        public bool Charging { get; set; }

        public void Reset()
        {
            regs[0] = 0x30;
            regs[1] = 0x1B;
            regs[2] = 0x60;
            regs[3] = 0x11;
            regs[4] = 0xB2;
            regs[5] = 0x9A;
            regs[6] = 0x03;
            regs[7] = 0x4B;
            regs[9] = 0x00;
            regs[10] = 0x23;
            pointer = 0;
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
                var r = pointer++;
                if(r == 1 && (data[i] & 0x80) != 0)
                {
                    Reset();
                    continue;
                }
                if(r <= 7)
                {
                    regs[r] = data[i];
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                var r = pointer++;
                if(r == 8)
                {
                    // VBUS_STAT (USB host), CHRG_STAT, PG_STAT
                    result[i] = (byte)((UsbPower ? 0x40 | 0x04 : 0) | (Charging ? 0x10 : 0x00));
                }
                else
                {
                    result[i] = r < regs.Length ? regs[r] : (byte)0;
                }
            }
            return result;
        }

        public void FinishTransmission()
        {
        }

        private readonly byte[] regs = new byte[11];
        private byte pointer;
    }
}
