//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// OmniVision OV7670/OV7675 camera control interface (SCCB, I2C address 0x21): 256 registers with PID 0x0A = 0x76 and
    /// VER 0x0B = 0x73 (<c>version</c>; 0x73 for both parts), MIDH/MIDL 0x1C/0x1D = 0x7FA2, COM7 0x12 reset bit
    /// self-clearing. The picture itself comes through the DCMI model.
    /// </summary>
    public class OV767x : II2CPeripheral
    {
        public OV767x(byte version = 0x73)
        {
            this.version = version;
            Reset();
        }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x0A] = 0x76;
            regs[0x0B] = version;
            regs[0x1C] = 0x7F;
            regs[0x1D] = 0xA2;
            pointer = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            if(data.Length > 1)
            {
                var v = data[1];
                if(pointer == 0x12 && (v & 0x80) != 0)
                {
                    Reset();
                    return;
                }
                if(pointer != 0x0A && pointer != 0x0B)
                {
                    regs[pointer] = v;
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = regs[pointer];
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private readonly byte[] regs = new byte[256];
        private readonly byte version;
        private byte pointer;
    }
}
