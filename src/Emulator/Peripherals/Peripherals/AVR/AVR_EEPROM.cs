//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.IO;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// Classic megaAVR EEPROM: EECR (+0), EEDR (+1), EEARL (+2), EEARH (+3). EERE reads at once; EEPE after
    /// EEMPE programs EEDR at EEAR (erase and write, erase only or write only by EEPM) in 3.4 ms (1.8 ms for
    /// erase or write only), with EEPE set meanwhile. The content (erased: 0xFF) survives machine resets and
    /// can be loaded from or saved to a file. GPIO output: EEPROM ready (EERIE while EEPE is clear).
    /// </summary>
    public class AVR_EEPROM : IBytePeripheral, IKnownSize
    {
        public AVR_EEPROM(IMachine machine, int size = 1024, long frequency = 16000000)
        {
            this.size = size;
            this.frequency = frequency;
            content = new byte[size];
            for(var i = 0; i < size; i++)
            {
                content[i] = 0xFF;
            }
            clock = new AVR_CycleClock(machine, this, frequency, "eeprom");
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 4;

        public GPIO IRQ { get; }

        public byte[] Content => content;

        public void LoadFile(string path)
        {
            var data = File.ReadAllBytes(path);
            Array.Copy(data, content, Math.Min(data.Length, size));
        }

        public void SaveFile(string path)
        {
            File.WriteAllBytes(path, content);
        }

        public byte Peek(int address) => content[address % size];

        public void Poke(int address, byte value)
        {
            content[address % size] = value;
        }

        public void Reset()
        {
            clock.Reset();
            eecr = 0;
            eedr = 0;
            eear = 0;
            Update();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0: return eecr;
            case 1: return eedr;
            case 2: return (byte)eear;
            case 3: return (byte)(eear >> 8);
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0:
                if((eecr & 0x02) != 0)
                {
                    // programming: only EERIE may change
                    eecr = (byte)((eecr & ~0x08) | (value & 0x08));
                    break;
                }
                var mpe = (eecr & 0x04) != 0;
                eecr = (byte)(value & 0x3C);
                if((value & 0x01) != 0)
                {
                    eedr = content[eear % size];
                }
                if((value & 0x02) != 0 && mpe)
                {
                    Program();
                }
                eecr &= unchecked((byte)~0x04);   // EEMPE lasts four cycles
                if((value & 0x04) != 0 && (value & 0x02) == 0)
                {
                    eecr |= 0x04;
                }
                break;
            case 1: eedr = value; break;
            case 2: eear = (ushort)((eear & 0xFF00) | value); break;
            case 3: eear = (ushort)(((eear & 0x00FF) | (value << 8)) & (size - 1)); break;
            default: break;
            }
            Update();
        }

        private void Program()
        {
            var mode = (eecr >> 4) & 3;
            var address = eear % size;
            var data = eedr;
            switch(mode)
            {
            case 0: content[address] = data; break;
            case 1: content[address] = 0xFF; break;
            case 2: content[address] &= data; break;
            default: break;
            }
            eecr |= 0x02;
            var seconds = mode == 0 ? 3.4e-3 : 1.8e-3;
            clock.Schedule((ulong)(seconds * frequency), () =>
            {
                eecr &= unchecked((byte)~0x02);
                Update();
            });
        }

        private void Update()
        {
            IRQ.Set((eecr & 0x08) != 0 && (eecr & 0x02) == 0);
        }

        private readonly int size;
        private readonly long frequency;
        private readonly byte[] content;
        private readonly AVR_CycleClock clock;
        private byte eecr, eedr;
        private ushort eear;
    }
}
