//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // TI CC23x0 I/O controller (IOC at 0x40003000), register map from the SimpleLink Low Power F3 device header
    // cc23x0r5/inc/hw_ioc.h: 0x000 DESC, 0x004 DESCEX, 0x100 + 4 n IOCn for DIO0-25 (PORTCFG b2:0 pin function, PULLCTL
    // b14:13 1 = down / 2 = up, EDGEDET b17:16 1 = falling / 2 = rising / 3 = both, WUENSB b18, WUCFGSD b21:20, IOMODE
    // b26:24, INPEN b29 input buffer, HYSTEN b30). The other registers (DTB, EVT, ...) are kept as storage.
    // This model only stores the configuration; CC23X0_GPIO reads INPEN, PULLCTL and EDGEDET from it.
    // Reset values are not in the header: everything resets to 0 here (DESC/DESCEX too).
    // Not modelled: pin functions other than GPIO (PORTCFG), inverted/open-drain IOMODE, wake-up, hysteresis.
    public class CC23X0_IOC : IDoubleWordPeripheral, IKnownSize
    {
        public CC23X0_IOC(IMachine machine)
        {
            Reset();
        }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0 || offset >= Size || (offset & 3) != 0)
            {
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
            return regs[offset / 4];
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 8 || offset >= Size || (offset & 3) != 0)
            {
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled or read-only offset 0x{1:X}", value, offset);
                return;
            }
            regs[offset / 4] = value;
            if(offset >= IocBase && offset < IocBase + 4 * NumberOfPins)
            {
                Changed?.Invoke((int)((offset - IocBase) / 4));
            }
        }

        public uint Config(int pin) => pin >= 0 && pin < NumberOfPins ? regs[(IocBase / 4) + pin] : 0;

        public bool InputEnabled(int pin) => (Config(pin) & (1u << 29)) != 0;

        public uint Pull(int pin) => (Config(pin) >> 13) & 3;

        public uint EdgeDetect(int pin) => (Config(pin) >> 16) & 3;

        public event Action<int> Changed;

        public long Size => 0x400;

        public const int NumberOfPins = 26;

        private const long IocBase = 0x100;
        private readonly uint[] regs = new uint[0x100];
    }
}
