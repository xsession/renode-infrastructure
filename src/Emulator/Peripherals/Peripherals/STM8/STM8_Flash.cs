//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.STM8
{
    /// <summary>
    /// Programming of flash, EEPROM and option bytes from the program, at 0x804000: what the program writes to 0x4000 and up comes
    /// here. A write happens at once; EOP follows after the time it takes. Blocks are erased and written without stopping the CPU.
    /// </summary>
    public class STM8_Flash : IBytePeripheral, IKnownSize
    {
        /// <param name="block">Bytes in a block: 64 or 128.</param>
        /// <param name="eeprom">Bytes of EEPROM at 0x4000.</param>
        /// <param name="flash">Bytes of flash at 0x8000.</param>
        public STM8_Flash(IMachine machine, STM8_System system, int flash, int eeprom, int block = 64)
        {
            this.machine = machine;
            this.system = system;
            this.flash = flash;
            this.eeprom = eeprom;
            this.block = block;
            done = system.Master.NewAlarm("flash", () =>
            {
                status |= 4;
                control2 = 0;
                count = 0;
                system.SetLine(24, (control1 & 2) != 0);
            });
            system.Flash = this;
            system.WasReset += OnReset;
            OnReset();
        }

        public long Size => 0x24000;

        public byte ReadByte(long offset) => machine.SystemBus.ReadByte((ulong)offset + 0x4000);

        public void WriteByte(long offset, byte value)
        {
            var a = (int)offset + 0x4000;
            var isFlash = a >= 0x8000 && a < 0x8000 + flash;
            var isData = a < 0x4000 + eeprom;
            var isOption = a >= 0x4800 && a < 0x480B;
            if(!isFlash && !isData && !isOption)
            {
                return;
            }
            if((status & (isFlash ? 2 : 8)) == 0 || (isOption && (control2 & 0x80) == 0))
            {
                this.Log(LogLevel.Warning, "Write of 0x{0:X2} to 0x{1:X}, which is locked", value, a);
                status |= 1;                    // WR_PG_DIS
                return;
            }
            if((control2 & 0x20) != 0 && !isOption)
            {
                if(++count >= 4)
                {
                    Fill(a & ~(block - 1));
                    Finish(3e-3);
                }
                return;
            }
            machine.SystemBus.WriteByte((ulong)a, value);
            var blocks = (control2 & 0x11) != 0;
            var words = (control2 & 0x40) != 0;
            if(++count >= (blocks ? block : words ? 4 : 1))
            {
                Finish((control2 & 0x10) != 0 ? 3e-3 : 6e-3);
            }
        }

        public void Reset()
        {
        }

        internal byte ReadRegister(int address)
        {
            switch(address)
            {
            case 0x505A: return control1;
            case 0x505B: return control2;
            case 0x505C: return (byte)~control2;
            case 0x505F:
            {
                var v = status;
                status &= 0xFA;
                system.SetLine(24, false);
                return v;
            }
            default: return 0;
            }
        }

        internal void WriteRegister(int address, byte value)
        {
            switch(address)
            {
            case 0x505A: control1 = (byte)(value & 0x0F); break;
            case 0x505B: control2 = value; count = 0; break;
            case 0x505F: status &= (byte)(value | 0xF5); break;             // locks again
            case 0x5062: Key(value, 0x56, 0xAE, ref programKey, 2); break;
            case 0x5064: Key(value, 0xAE, 0x56, ref dataKey, 8); break;
            }
        }

        private void Key(byte value, byte first, byte second, ref bool half, byte unlock)
        {
            if(half && value == second)
            {
                status |= unlock;
            }
            half = value == first;
        }

        private void Fill(int start)
        {
            for(var i = 0; i < block; i++)
            {
                machine.SystemBus.WriteByte((ulong)(start + i), 0);
            }
        }

        private void Finish(double seconds)
        {
            count = 0;
            done.In((ulong)Math.Max(1, seconds * system.Master.Frequency));
        }

        private void OnReset()
        {
            status = 0x40;
            control1 = control2 = 0;
            count = 0;
            programKey = dataKey = false;
            done.Cancel();
        }

        private readonly IMachine machine;
        private readonly STM8_System system;
        private readonly CycleClock.Alarm done;
        private readonly int flash, eeprom, block;
        private byte status, control1, control2;
        private bool programKey, dataKey;
        private int count;
    }
}
