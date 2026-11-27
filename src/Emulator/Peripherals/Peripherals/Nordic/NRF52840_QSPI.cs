//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// nRF52840 QSPI controller with an external NOR flash. The flash contents are the <c>flash</c>
    /// <see cref="MappedMemory"/>, which the platform maps at 0x12000000 for execute-in-place (XIPOFFSET is added to
    /// the CPU address by the controller; the model maps the memory once, so only XIPOFFSET = 0 is exact).
    /// ACTIVATE / READSTART / WRITESTART / ERASESTART / DEACTIVATE raise READY after the operation time (page
    /// program 0.8 ms per 256 bytes, sector erase 40 ms, block erase 150 ms, chip erase scaled by size; scaled by
    /// <see cref="TimeScale"/>). WRITE programs with NOR semantics (bits can only go from 1 to 0); ERASE sets 4 KB,
    /// 64 KB or the whole chip to 0xFF. Custom instructions (CINSTRCONF) implement the commands a driver uses:
    /// WREN/WRDI (0x06/0x04), RDSR (0x05, WIP and WEL), WRSR (0x01) with the quad-enable bit, RDCR (0x15), RDID
    /// (0x9F, <see cref="JedecId"/>), RSTEN/RST (0x66/0x99), DP/RDP (0xB9/0xAB), and RDSFDP (0x5A) returns 0xFF.
    /// STATUS reports READY and the flash status register (SREG).
    /// </summary>
    public class NRF52840_QSPI : NRF52_Base
    {
        public NRF52840_QSPI(IMachine machine, MappedMemory flash, uint jedecId = 0xC22817) : base(machine)
        {
            this.flash = flash;
            JedecId = jedecId;
            Reset();
        }

        /// <summary>Manufacturer, type and capacity bytes returned by RDID (MX25R6435F: 0xC22817).</summary>
        public uint JedecId { get; set; }

        public double TimeScale { get; set; } = 1.0;

        public override void Reset()
        {
            token++;
            statusRegister = 0;
            configRegister = 0;
            writeEnabled = false;
            busy = false;
            base.Reset();
        }

        protected override void ResetValues()
        {
            W(0x524, 0xFFFFFFFF);
            W(0x528, 0xFFFFFFFF);
            W(0x52C, 0xFFFFFFFF);
            W(0x530, 0xFFFFFFFF);
            W(0x534, 0xFFFFFFFF);
            W(0x538, 0xFFFFFFFF);
            W(0x614, 0xFFFFFFFF);
            W(0x600, 0x00040480);
        }

        protected override bool TryRead(long offset, out uint value)
        {
            if(offset == 0x604) // STATUS
            {
                value = ((uint)Sreg << 24) | (busy ? 0u : 0x8u) | (deepPowerDown ? 0x4u : 0u);
                return true;
            }
            value = 0;
            return false;
        }

        protected override void OnTask(long offset)
        {
            if((R(Enable) & 1) == 0)
            {
                return;
            }
            switch(offset)
            {
            case 0x0: // ACTIVATE
                Ready(5);
                break;
            case 0x4: // READSTART
            {
                var src = R(0x504);
                var dst = R(0x508);
                var cnt = R(0x50C) & 0xFFFFF;
                var data = new byte[cnt];
                flash.ReadBytes(src, (int)cnt, data, 0);
                sysbus.WriteBytes(data, dst, 0, (int)cnt);
                Ready(cnt / 4.0 * 0.0625 + 2);
                break;
            }
            case 0x8: // WRITESTART
            {
                var dst = R(0x510);
                var src = R(0x514);
                var cnt = R(0x518) & 0xFFFFF;
                var data = new byte[cnt];
                sysbus.ReadBytes(src, (int)cnt, data, 0);
                var old = new byte[cnt];
                flash.ReadBytes(dst, (int)cnt, old, 0);
                for(var i = 0; i < cnt; i++)
                {
                    old[i] &= data[i];
                }
                flash.WriteBytes(dst, old, 0, (int)cnt);
                busyFlash = true;
                Ready(800.0 * Math.Ceiling(cnt / 256.0));
                break;
            }
            case 0xC: // ERASESTART
            {
                var ptr = R(0x51C);
                long start, length;
                double us;
                switch(R(0x520) & 3)
                {
                case 0: start = ptr & ~0xFFFL; length = 0x1000; us = 40000; break;
                case 1: start = ptr & ~0xFFFFL; length = 0x10000; us = 150000; break;
                default: start = 0; length = flash.Size; us = 150000 * (flash.Size / 0x10000) / 4; break;
                }
                var ff = new byte[length];
                for(var i = 0; i < ff.Length; i++)
                {
                    ff[i] = 0xFF;
                }
                flash.WriteBytes(start, ff, 0, ff.Length);
                busyFlash = true;
                Ready(us);
                break;
            }
            case 0x10: // DEACTIVATE
                Ready(1);
                break;
            }
        }

        protected override void OnWrite(long offset, uint oldValue, uint value)
        {
            if(offset == 0x634 && (R(Enable) & 1) != 0) // CINSTRCONF
            {
                CustomInstruction(value);
            }
        }

        private byte Sreg => (byte)(statusRegister | (busyFlash ? 1 : 0) | (writeEnabled ? 2 : 0));

        private void CustomInstruction(uint config)
        {
            var opcode = (byte)config;
            var length = (int)((config >> 8) & 0xF); // 1 = opcode only, n = opcode + n-1 data bytes
            var dataIn = new byte[8];
            for(var i = 0; i < 4; i++)
            {
                dataIn[i] = (byte)(R(0x638) >> (8 * i));
                dataIn[4 + i] = (byte)(R(0x63C) >> (8 * i));
            }
            var dataOut = new byte[8];
            switch(opcode)
            {
            case 0x06: writeEnabled = true; break;
            case 0x04: writeEnabled = false; break;
            case 0x05: dataOut[0] = Sreg; break;
            case 0x15: dataOut[0] = configRegister; dataOut[1] = 0; break;
            case 0x01:
                if(writeEnabled)
                {
                    statusRegister = (byte)(dataIn[0] & 0xFC);
                    if(length > 2)
                    {
                        configRegister = dataIn[1];
                    }
                    writeEnabled = false;
                }
                break;
            case 0x9F:
                dataOut[0] = (byte)(JedecId >> 16);
                dataOut[1] = (byte)(JedecId >> 8);
                dataOut[2] = (byte)JedecId;
                break;
            case 0x66: break;
            case 0x99: statusRegister = 0; writeEnabled = false; break;
            case 0xB9: deepPowerDown = true; break;
            case 0xAB: deepPowerDown = false; dataOut[0] = (byte)JedecId; break;
            default:
                for(var i = 0; i < 8; i++)
                {
                    dataOut[i] = 0xFF;
                }
                this.Log(LogLevel.Debug, "Custom instruction 0x{0:X2} answered with 0xFF", opcode);
                break;
            }
            W(0x638, BitConverter.ToUInt32(dataOut, 0));
            W(0x63C, BitConverter.ToUInt32(dataOut, 4));
            Ready(length * 0.5 + 1);
        }

        private void Ready(double microseconds)
        {
            busy = true;
            var t = token;
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * Math.Max(1, microseconds * TimeScale), _ =>
            {
                if(t != token)
                {
                    return;
                }
                busy = false;
                busyFlash = false;
                RaiseEvent(0x100);
            });
        }

        private int token;
        private bool busy;
        private bool busyFlash;
        private bool writeEnabled;
        private bool deepPowerDown;
        private byte statusRegister;
        private byte configRegister;

        private readonly MappedMemory flash;
    }
}
