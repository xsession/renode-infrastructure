//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    // HDSC/XHSC HC32F460 SYSREG (power, clock and reset registers at 0x40054000; offsets from hc32f460.h M4_SYSREG_TypeDef,
    // clock formulas from the DDL's hc32f460_clk.c CLK_GetClockFreq and system_hc32f460.c SystemCoreClockUpdate):
    // 0x20 CMU_SCFGR (HCLKS b26:24 = HCLK shift), 0x26 CMU_CKSWR (CKSW b2:0: 0 HRC, 1 MRC 8 MHz (reset), 2 LRC 32.768 kHz,
    // 3 XTAL, 4 XTAL32, 5 MPLL), 0x2A CMU_PLLCR (MPLLOFF b0, reset 1), 0x32 CMU_XTALCR (XTALSTP b0, reset 1), 0x36 CMU_HRCCR,
    // 0x3C CMU_OSCSTBSR (HRCSTBF b0, XTALSTBF b3, MPLLSTBF b5, UPLLSTBF b6), 0x100 CMU_PLLCFGR (MPLLM b4:0, PLLSRC b7 0 XTAL
    // / 1 HRC, MPLLN b16:8, MPLLR/Q/P b23:20/b27:24/b31:28; MPLL = src / (M+1) * (N+1) / (P+1)), 0x3FE PWR_FPRC.
    // Every other byte is storage. An oscillator reports stable as soon as it runs (HRC unless HRCSTP, XTAL unless XTALSTP,
    // MPLL unless MPLLOFF); HCLK drives <c>systick</c>. The HRC frequency is a property (16 MHz, or 20 MHz when ICG1 selects
    // it). Not modelled: the FPRC write protection (writes are always taken), PCLK0-4/EXCLK dividers' users (no timers here),
    // UPLL, clock failure detection, power modes, reset flags (RMU_RSTF0 reads 0).
    public class HC32F460_SYSREG : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public HC32F460_SYSREG(IMachine machine, IHasFrequency systick = null, long xtalFrequency = 8000000, long hrcFrequency = 16000000)
        {
            this.systick = systick;
            XtalFrequency = xtalFrequency;
            HrcFrequency = hrcFrequency;
            Reset();
        }

        public void Reset()
        {
            for(var i = 0; i < memory.Length; i++)
            {
                memory[i] = 0;
            }
            memory[CkswrOffset] = 1;
            memory[PllcrOffset] = 1;
            memory[XtalcrOffset] = 1;
            memory[UpllcrOffset] = 1;
            UpdateClocks();
        }

        public long Size => 0x800;
        public long XtalFrequency { get; set; }
        public long HrcFrequency { get; set; }

        public long SystemClock
        {
            get
            {
                switch(memory[CkswrOffset] & 7)
                {
                case 0: return HrcFrequency;
                case 1: return 8000000;
                case 2: return 32768;
                case 3: return XtalFrequency;
                case 4: return 32768;
                default:
                    var cfg = Read32(PllcfgrOffset);
                    var input = (cfg & 0x80) != 0 ? HrcFrequency : XtalFrequency;
                    return input / ((cfg & 0x1F) + 1) * (((cfg >> 8) & 0x1FF) + 1) / ((cfg >> 28) + 1);
                }
            }
        }

        public long Hclk => SystemClock >> (int)((Read32(ScfgrOffset) >> 24) & 7);

        public byte ReadByte(long offset)
        {
            if(offset == OscstbsrOffset)
            {
                return Stable();
            }
            return memory[offset];
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset == OscstbsrOffset)
            {
                return;
            }
            memory[offset] = value;
            if(offset == CkswrOffset || (offset >= ScfgrOffset && offset < ScfgrOffset + 4) || (offset >= PllcfgrOffset && offset < PllcfgrOffset + 4))
            {
                UpdateClocks();
            }
        }

        public ushort ReadWord(long offset) => (ushort)(ReadByte(offset) | (ReadByte(offset + 1) << 8));

        public void WriteWord(long offset, ushort value)
        {
            WriteByte(offset, (byte)value);
            WriteByte(offset + 1, (byte)(value >> 8));
        }

        public uint ReadDoubleWord(long offset) => (uint)(ReadWord(offset) | (ReadWord(offset + 2) << 16));

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteWord(offset, (ushort)value);
            WriteWord(offset + 2, (ushort)(value >> 16));
        }

        private uint Read32(int offset) => (uint)(memory[offset] | (memory[offset + 1] << 8) | (memory[offset + 2] << 16) | (memory[offset + 3] << 24));

        private byte Stable()
        {
            byte value = 0;
            if((memory[HrccrOffset] & 1) == 0)
            {
                value |= 1;
            }
            if((memory[XtalcrOffset] & 1) == 0)
            {
                value |= 1 << 3;
            }
            if((memory[PllcrOffset] & 1) == 0)
            {
                value |= 1 << 5;
            }
            if((memory[UpllcrOffset] & 1) == 0)
            {
                value |= 1 << 6;
            }
            return value;
        }

        private void UpdateClocks()
        {
            if(systick != null)
            {
                systick.Frequency = (ulong)Hclk;
            }
            this.Log(LogLevel.Debug, "SYSCLK {0} Hz, HCLK {1} Hz", SystemClock, Hclk);
        }

        private const int ScfgrOffset = 0x20, CkswrOffset = 0x26, PllcrOffset = 0x2A, UpllcrOffset = 0x2E, XtalcrOffset = 0x32,
            HrccrOffset = 0x36, OscstbsrOffset = 0x3C, PllcfgrOffset = 0x100;
        private readonly byte[] memory = new byte[0x800];
        private readonly IHasFrequency systick;
    }
}
