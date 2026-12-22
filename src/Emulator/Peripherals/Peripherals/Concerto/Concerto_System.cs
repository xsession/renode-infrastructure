//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.TIC2000;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>A register block that the C28 also sees (through <see cref="Concerto_C28Window"/>).</summary>
    public interface IConcertoC28View : IPeripheral
    {
        /// <summary>32-bit register at C28 byte offset (2 x word offset).</summary>
        uint C28Read(long offset);
        /// <summary>Write the bits of <paramref name="mask"/> (a 16-bit write covers half a register).</summary>
        void C28Write(long offset, uint value, uint mask);
    }

    /// <summary>
    /// The C28 view of a shared register block: 16-bit accesses select half of a 32-bit register
    /// (low word at the even word address), 32-bit accesses the whole register.
    /// </summary>
    public class Concerto_C28Window : IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public Concerto_C28Window(IConcertoC28View target, long size = 0x80)
        {
            this.target = target;
            Size = size;
        }

        public long Size { get; }

        public void Reset()
        {
        }

        public ushort ReadWord(long offset)
        {
            return (ushort)(target.C28Read(offset & ~3L) >> (int)(8 * (offset & 2)));
        }

        public void WriteWord(long offset, ushort value)
        {
            var shift = (int)(8 * (offset & 2));
            target.C28Write(offset & ~3L, (uint)value << shift, 0xFFFFu << shift);
        }

        public uint ReadDoubleWord(long offset)
        {
            return target.C28Read(offset & ~3L);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            target.C28Write(offset & ~3L, value, 0xFFFFFFFF);
        }

        private readonly IConcertoC28View target;
    }

    /// <summary>
    /// Shared clock configuration (SPRUH22 1.8, 1.13.7). M3 view at 0x400FB800 (0x80 bytes), C28 view
    /// of SYSPLLCTL/SYSPLLMULT/SYSPLLSTS/SYSDIVSEL at word 0x4400 through a <see cref="Concerto_C28Window"/>.
    /// PLLSYSCLK = OSCCLK x (SPLLIMULT + SPLLFMULT/4) / 2 with the PLL enabled and in the path
    /// (SPLLEN, SPLLCLKEN; IMULT 0 bypasses), otherwise OSCCLK; divided by SYSDIVSEL (1, 2, 4, 8). The
    /// C28 runs at PLLSYSCLK (stopped by CCLKOFF), the M3 at PLLSYSCLK / M3SSDIVSEL (1, 2, 4). The PLL
    /// locks at once. The clock semaphore (MCLKREQUEST/CCLKREQUEST in the IPC block) decides which core
    /// may write the PLL registers.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_Clocks : IDoubleWordPeripheral, IKnownSize, IConcertoC28View
    {
        public Concerto_Clocks(IMachine machine, long oscillatorFrequency = 20000000, BaseCPU m3 = null, BaseCPU c28 = null)
        {
            this.machine = machine;
            osc = (ulong)oscillatorFrequency;
            this.m3 = m3;
            this.c28 = c28;
            Reset();
        }

        public long Size => 0x80;
        public event Action ClockChanged;

        public ulong OscClk => osc;
        public ulong PllSysClk { get; private set; }
        public ulong C28Clk => (cclkoff & 1) != 0 ? 0 : PllSysClk;
        public ulong M3Clk => PllSysClk / (ulong)(1 << (int)Math.Min(2u, m3ssdivsel & 3));

        /// <summary>0 = M3 owns the PLL registers, 1 = C28 (clock semaphore SEM = 01).</summary>
        public bool C28OwnsClocks { get; set; }

        public void Reset()
        {
            syspllctl = 0;
            syspllmult = 0;
            sysdivsel = 3;
            m3ssdivsel = 2;
            upllctl = upllmult = 0;
            mclken = mclklimit = 0;
            xpllclkcfg = 3;
            cclkoff = 0;
            canbclksel[0] = canbclksel[1] = 0;
            C28OwnsClocks = false;
            Recompute();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return syspllctl;
            case 0x04: return syspllmult;
            case 0x08: return 1;            // SYSPLLLOCKS
            case 0x0C: return sysdivsel;
            case 0x10: return m3ssdivsel;
            case 0x20: return upllctl;
            case 0x24: return upllmult;
            case 0x28: return 1;            // UPLLLOCKS
            case 0x30: return 0;            // MCLKSTS
            case 0x3C: return mclken;
            case 0x40: return mclklimit;
            case 0x50: return xpllclkcfg;
            case 0x60: return cclkoff;
            case 0x70: return canbclksel[0];
            case 0x74: return canbclksel[1];
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0x10 && C28OwnsClocks)
            {
                this.Log(LogLevel.Warning, "M3 write to 0x{0:X} ignored: the C28 owns the clock semaphore", offset);
                return;
            }
            WritePll(offset, value);
            switch(offset)
            {
            case 0x10: m3ssdivsel = value & 3; Recompute(); break;
            case 0x20: upllctl = value & 3; break;
            case 0x24: upllmult = value & 0x3FF; break;
            case 0x3C: mclken = value & 0x10001; break;
            case 0x40: mclklimit = value; break;
            case 0x50: xpllclkcfg = value & 3; break;
            case 0x60: cclkoff = value & 1; Recompute(); break;
            case 0x70: canbclksel[0] = value & 3; break;
            case 0x74: canbclksel[1] = value & 3; break;
            }
        }

        public uint C28Read(long offset)
        {
            return offset < 0x10 ? ReadDoubleWord(offset) : 0;
        }

        public void C28Write(long offset, uint value, uint mask)
        {
            if(offset >= 0x10)
            {
                return;
            }
            if(!C28OwnsClocks)
            {
                this.Log(LogLevel.Warning, "C28 write to 0x{0:X} ignored: it does not own the clock semaphore", offset);
                return;
            }
            WritePll(offset, (ReadDoubleWord(offset) & ~mask) | (value & mask));
        }

        private void WritePll(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: syspllctl = value & 3; Recompute(); break;
            case 0x04: syspllmult = value & 0x37F; Recompute(); break;
            case 0x0C: sysdivsel = value & 3; Recompute(); break;
            }
        }

        private void Recompute()
        {
            var imult = syspllmult & 0x7F;
            var pllOn = (syspllctl & 3) == 3 && imult != 0;
            var fout = pllOn ? osc * (4 * imult + ((syspllmult >> 8) & 3)) / 4 / 2 : osc;
            PllSysClk = fout >> (int)(sysdivsel & 3);
            SetMips(m3, M3Clk);
            SetMips(c28, C28Clk);
            ClockChanged?.Invoke();
        }

        private static void SetMips(BaseCPU cpu, ulong hz)
        {
            if(cpu != null)
            {
                cpu.PerformanceInMips = (uint)Math.Max(1, hz / 1000000);
            }
        }

        private readonly IMachine machine;
        private readonly ulong osc;
        private readonly BaseCPU m3, c28;
        private readonly uint[] canbclksel = new uint[2];
        private uint syspllctl, syspllmult, sysdivsel, m3ssdivsel, upllctl, upllmult, mclken, mclklimit, xpllclkcfg, cclkoff;
    }

    /// <summary>
    /// M3 system control at 0x400FE000 (SPRUH22 1.13.2, 1.13.7): DID0/DID1 (F28M35x, <c>partNumber</c>),
    /// DC1-DC10 (all peripherals present), SRCR0-3 software resets (the peripheral in
    /// <see cref="RegisterReset"/> is reset while its bit is set), MRESC (POR at power-up), RCC, GPIOHBCTL,
    /// RCGC/SCGC/DCGC0-3 clock gates (stored: the peripherals work with their gate off) and DSLPCLKCFG.
    /// Writes need MWRALLOW (<see cref="Concerto_SysConfig"/>).
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_SysCtl : IDoubleWordPeripheral, IKnownSize
    {
        public Concerto_SysCtl(IMachine machine, int partNumber = 0xA3)
        {
            this.machine = machine;
            this.partNumber = partNumber;
            mresc = 0x1;    // POR
            Reset();
        }

        public long Size => 0x1000;
        public Concerto_SysConfig Config { get; set; }

        public void Reset()
        {
            for(var i = 0; i < 4; i++)
            {
                srcr[i] = 0;
                rcgc[i] = scgc[i] = dcgc[i] = 0;
            }
            rcc = 0;
            gpiohbctl = 0;
            dslpclkcfg = 0;
        }

        /// <summary>Peripheral reset by SRCRn bit b.</summary>
        public void RegisterReset(int register, int bit, IPeripheral peripheral)
        {
            resets[register * 32 + bit] = peripheral;
        }

        /// <summary>Reset cause bits ORed in after the next reset.</summary>
        public void SetResetCause(uint bits)
        {
            mresc |= bits;
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return 0x20400000 | 0x0001;                         // DID0: VER 2, CLASS 0x40, REVID
            case 0x04: return 0x11000000 | ((uint)partNumber << 16) | (4u << 13) | (2u << 5) | (1u << 3) | 4u | 2u;
            case 0x10: return 0x10000019;                                  // DC1: WDT1, PLL, WDT0, JTAG
            case 0x14: return 0x400F50FFu;                                 // DC2: EPI, timers, I2C, SSI, UART
            case 0x1C: return 0x000F01FFu;                                 // DC4: GPIO ports, uDMA, EMAC, USB (stand-in)
            case 0x24: return 0x00000013;                                  // DC6: USB OTG
            case 0x28: return 0xFFFFFFFF;                                  // DC7: uDMA channels
            case 0x40: case 0x44: case 0x48: case 0x4C: return srcr[(offset - 0x40) / 4];
            case 0x5C: return mresc;
            case 0x60: return rcc;
            case 0x6C: return gpiohbctl;
            case 0x144: return dslpclkcfg;
            case 0x194: return 0x00000003;                                 // DC10: CAN0/1
            default:
                if(offset >= 0x100 && offset < 0x130)
                {
                    var i = (int)((offset - 0x100) / 4);
                    return i < 4 ? rcgc[i] : i < 8 ? scgc[i - 4] : dcgc[i - 8];
                }
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x5C)
            {
                mresc &= value;     // write 0 to clear
                return;
            }
            if(Config != null && !Config.WriteAllowed)
            {
                this.Log(LogLevel.Warning, "write to 0x{0:X} ignored (MWRALLOW)", offset);
                return;
            }
            switch(offset)
            {
            case 0x40: case 0x44: case 0x48: case 0x4C:
            {
                var r = (int)((offset - 0x40) / 4);
                var rising = value & ~srcr[r];
                srcr[r] = value;
                for(var b = 0; b < 32; b++)
                {
                    if((rising & (1u << b)) != 0 && resets.TryGetValue(r * 32 + b, out var p))
                    {
                        p.Reset();
                    }
                }
                break;
            }
            case 0x60: rcc = value & 0x08000000; break;
            case 0x6C: gpiohbctl = value & 0x1FF; break;
            case 0x144: dslpclkcfg = value; break;
            default:
                if(offset >= 0x100 && offset < 0x130)
                {
                    var i = (int)((offset - 0x100) / 4);
                    if(i < 4)
                    {
                        rcgc[i] = value;
                    }
                    else if(i < 8)
                    {
                        scgc[i - 4] = value;
                    }
                    else
                    {
                        dcgc[i - 8] = value;
                    }
                }
                break;
            }
        }

        /// <summary>RCGC2 bit n: GPIO port n uses the AHB aperture (GPIOHBCTL).</summary>
        public bool AhbGpio(int port) => (gpiohbctl & (1u << port)) != 0;

        private readonly IMachine machine;
        private readonly int partNumber;
        private readonly uint[] srcr = new uint[4], rcgc = new uint[4], scgc = new uint[4], dcgc = new uint[4];
        private readonly Dictionary<int, IPeripheral> resets = new Dictionary<int, IPeripheral>();
        private uint mresc, rcc, gpiohbctl, dslpclkcfg;
    }

    /// <summary>
    /// M3 system configuration at 0x400FB880 (0x200 bytes): low-power status CLPMSTAT (+0x00), reset
    /// control (+0x40: CRESCNF, CRESSTS, MWIR), device configuration (+0x80: MCNF, SERPLOOP, MCIBSTATUS,
    /// CCNF0-4, MEMCNF), write protection (+0x100: MWRALLOW key 0xA5A5A5A5, MLOCK) and the M3 NMI block
    /// (+0x180: MNMICFG, MNMIFLG, MNMIFLGCLR, MNMIFLGFRC, MNMIWDCNT, MNMIWDPRD).
    /// CRESCNF.M3RSnIN releases the C28 (the C-Boot ROM of <see cref="Concerto_IPC"/> starts) and clearing
    /// it holds the C28 in reset; ACIBRESET releases the analog subsystem. NMI flags raise the M3 NMI
    /// (output <c>nmi</c>, the NVIC); the NMI watchdog is not modelled (MNMIWDCNT stays 0).
    /// SERPLOOP connects <c>Uart4</c> and <c>Scia</c> (bit 8: each one's transmitted characters reach the
    /// other's receiver) and <c>Ssi3</c> and <c>Spia</c> (bits 1:0 = 10: SSI3 master, SPI-A slave; 11: SPI-A
    /// master, SSI3 slave), frame by frame.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_SysConfig : IDoubleWordPeripheral, IKnownSize
    {
        public Concerto_SysConfig(IMachine machine, IGPIOReceiver nmi = null)
        {
            this.machine = machine;
            this.nmi = nmi;
            Reset();
        }

        public long Size => 0x200;
        public bool WriteAllowed => mwrallow == 0xA5A5A5A5;
        public Concerto_IPC Ipc { get; set; }
        public Concerto_UART Uart4 { get; set; }
        public C2000_SCI Scia { get; set; }
        public Concerto_SSI Ssi3 { get; set; }
        public C2000_SPI Spia { get; set; }
        public bool AnalogReleased => (crescnf & (1u << 17)) != 0;

        public void Reset()
        {
            crescnf = 0;
            mwrallow = 0;
            mlock = 0;
            mnmicfg = 1;
            mnmiflg = 0;
            mnmiwdprd = 0xFFFF;
            serploop = 0;
            ApplyLoopback();
            UpdateNmi();
        }

        /// <summary>Raise M3 NMI flag bit <paramref name="bit"/> (MNMIFLG: 1 CLOCKFAIL, 2 ACIBERR, 3 C28PIENMI, ...).</summary>
        public void RaiseNmi(int bit)
        {
            mnmiflg |= (1u << bit) | 1u;
            UpdateNmi();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x000: return 0;                                   // CLPMSTAT
            case 0x040: return crescnf | 1;
            case 0x044: return (Ipc?.C28Running ?? false) || (crescnf & 0x10000) != 0 ? 1u : 0u;  // CRESSTS.CRES
            case 0x04C: return 0;                                   // MWIR
            case 0x080: return 0x00000003;                          // MCNF
            case 0x088: return serploop;
            case 0x08C: return AnalogReleased ? 1u : 0u;            // MCIBSTATUS
            case 0x090: return 0x0000FFFF;                          // CCNF0: ePWM1-9 present
            case 0x094: return 0x00003F07;                          // CCNF1: eCAP1-6, eQEP1-3
            case 0x098: return 0x00001511;                          // CCNF2: I2C, SPI, SCI, McBSP
            case 0x09C: return 0x0000000F;                          // CCNF3
            case 0x0A0: return 0x00000007;                          // CCNF4: C28 flash 512 KB
            case 0x0B0: return 0x000000FF;                          // MEMCNF: S0-S7
            case 0x100: return mwrallow;     // the value written (driverlib saves and restores it)
            case 0x104: return mlock;
            case 0x180: return mnmicfg;
            case 0x184: return mnmiflg;
            case 0x190: return 0;
            case 0x194: return mnmiwdprd;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x100)
            {
                mwrallow = value;
                return;
            }
            if(!WriteAllowed)
            {
                this.Log(LogLevel.Warning, "write to 0x{0:X} ignored (MWRALLOW)", 0x400FB880 + offset);
                return;
            }
            switch(offset)
            {
            case 0x040:
            {
                var old = crescnf;
                crescnf = value & 0x30000;
                if(((old ^ crescnf) & 0x10000) != 0)
                {
                    Ipc?.SetC28Reset((crescnf & 0x10000) == 0);
                }
                break;
            }
            case 0x088: serploop = value & 0x103; ApplyLoopback(); break;
            case 0x104: mlock |= value & 1; break;
            case 0x180: mnmicfg |= value & 0x201; break;    // NMIE is set-only
            case 0x188: mnmiflg &= ~value; if((mnmiflg & ~1u) == 0) { mnmiflg = 0; } UpdateNmi(); break;
            case 0x18C: if((value & ~1u) != 0) { RaiseNmi(0); mnmiflg |= value & ~1u; UpdateNmi(); } break;
            case 0x194: mnmiwdprd = value & 0xFFFF; break;
            }
        }

        private void UpdateNmi()
        {
            var level = (mnmiflg & 1) != 0 && (mnmicfg & 1) != 0;
            if(level != nmiLevel)
            {
                nmiLevel = level;
                nmi?.OnGPIO(-14, level);
            }
        }

        private readonly IMachine machine;
        private readonly IGPIOReceiver nmi;
        private bool nmiLevel;
        private void ApplyLoopback()
        {
            var uart = (serploop & 0x100) != 0 && Uart4 != null && Scia != null;
            if(uart != uartLinked)
            {
                Uart4.PaceTransmit = uart;
                if(uart)
                {
                    Uart4.CharReceived += Scia.WriteChar;
                    Scia.CharReceived += Uart4.WriteChar;
                }
                else
                {
                    Uart4.CharReceived -= Scia.WriteChar;
                    Scia.CharReceived -= Uart4.WriteChar;
                }
                uartLinked = uart;
            }
            if(Ssi3 != null && Spia != null)
            {
                var mode = serploop & 3;
                var spia = Spia;
                Ssi3.WordPeer = mode == 2 ? (Func<uint, uint>)(w => spia.SlaveTransfer((ushort)w)) : null;
                Spia.LoopbackPeer = mode == 3 ? Ssi3.SlaveHighByteFirst : null;
            }
        }

        private bool uartLinked;
        private uint crescnf, mwrallow, mlock, mnmicfg, mnmiflg, mnmiwdprd, serploop;
    }

    /// <summary>
    /// Inter-processor communication (SPRUH22 1.12, 1.13.11-13): M3 view at 0x400FB700, C28 view at word
    /// 0x4E00 (<see cref="Concerto_C28Window"/>). 32 flags each way: CTOMIPCSET/CLR (C28) and
    /// CTOMIPCACK/STS (M3), MTOCIPCSET/CLR/FLG (M3) and MTOCIPCACK/STS (C28). Flags 1-4 (bits 0-3) are
    /// interrupts: outputs CTOMIPC1-4 (M3 NVIC 80-83) and MTOCIPC1-4 (C28 PIE 11.1-11.4), high while the
    /// flag is set. COM/ADDR/DATAW/DATAR and BOOTSTS/BOOTMODE registers; MIPCCOUNTERL/H, a 64-bit
    /// counter of PLLSYSCLK; the flash pump and clock semaphores (keys 0xA5937EC/0xB95C813 on the M3,
    /// 0x4CE7395/0xE318C59 on the C28; SEM 00 or 1x M3, 01 C28).
    ///
    /// C-Boot ROM (SPRUH22 6.6): when the C28 leaves reset it is held (halted) with CTOMIPCBOOTSTS =
    /// CONTROL_SYSTEM_READY (2). An M3 command MTOCIPCCOM = 0x13 (execute boot mode) with flags 0 and 31
    /// starts the C28 at the RAM entry (word 0x0, BOOTMODE 1) or the flash entry (word 0x13FFF0,
    /// BOOTMODE 2) and acknowledges the flags; other modes or commands are NAKed (MTOCIPCDATAR =
    /// 1, not supported). <see cref="StartC28"/> starts it directly.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_IPC : IDoubleWordPeripheral, IKnownSize, IConcertoC28View
    {
        public Concerto_IPC(IMachine machine, CPU.C2000 c28 = null, Concerto_Clocks clocks = null)
        {
            this.machine = machine;
            this.c28 = c28;
            this.clocks = clocks;
            for(var i = 0; i < 4; i++)
            {
                CtoM[i] = new GPIO();
                MtoC[i] = new GPIO();
            }
            Reset();
        }

        public long Size => 0x80;
        public GPIO CtoMIPC1 => CtoM[0];
        public GPIO CtoMIPC2 => CtoM[1];
        public GPIO CtoMIPC3 => CtoM[2];
        public GPIO CtoMIPC4 => CtoM[3];
        public GPIO MtoCIPC1 => MtoC[0];
        public GPIO MtoCIPC2 => MtoC[1];
        public GPIO MtoCIPC3 => MtoC[2];
        public GPIO MtoCIPC4 => MtoC[3];

        /// <summary>The C28 has been started (boot command or <see cref="StartC28"/>).</summary>
        public bool C28Running { get; private set; }

        public void Reset()
        {
            ctom = mtoc = 0;
            ctomCom = ctomAddr = ctomDataW = ctomDataR = 0;
            mtocCom = mtocAddr = mtocDataW = mtocDataR = 0;
            bootSts = 0;
            bootMode = 0;
            pumpSem = clkSem = 0;
            counterBase = machine.ElapsedVirtualTime.TimeElapsed;
            Update();
            SetC28Reset(true);
        }

        /// <summary>Hold the C28 in reset (true) or release it into the C-Boot ROM wait state (false).</summary>
        public void SetC28Reset(bool reset)
        {
            if(reset)
            {
                C28Running = false;
                bootSts = 0;
                if(c28 != null)
                {
                    c28.IsHalted = true;
                }
                return;
            }
            if(c28 != null && !C28Running)
            {
                c28.IsHalted = true;
            }
            bootSts = 0x00000002;   // CONTROL_SYSTEM_READY
        }

        /// <summary>Start the C28 at word address <paramref name="word"/> (as the C-Boot ROM's boot to RAM/flash).</summary>
        public void StartC28(ulong word)
        {
            if(c28 == null)
            {
                return;
            }
            c28.PC = (uint)CPU.C2000.BusAddress(word);
            c28.IsHalted = false;
            C28Running = true;
            bootSts = 0x80000003;   // C-Boot ROM starting an application, command ACK
            this.Log(LogLevel.Info, "C28 started at word 0x{0:X}", word);
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x04: return ctom;                 // CTOMIPCSTS
            case 0x10: return mtoc;                 // MTOCIPCFLG
            case 0x48: return pumpSem;
            case 0x4C: return clkSem;
            default: return Common(offset);
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: ctom &= ~value; Update(); break;         // CTOMIPCACK
            case 0x08: mtoc |= value; Update(); MtoCCommand(); break;
            case 0x0C: mtoc &= ~value; Update(); break;
            case 0x30: mtocCom = value; break;
            case 0x34: mtocAddr = value; break;
            case 0x38: mtocDataW = value; break;
            case 0x2C: ctomDataR = value; break;
            case 0x44: bootMode = value; break;
            case 0x48: pumpSem = Semaphore(pumpSem, value, 0xA5937EC, true); break;
            case 0x4C:
                clkSem = Semaphore(clkSem, value, 0xB95C813, true);
                if(clocks != null)
                {
                    clocks.C28OwnsClocks = clkSem == 1;
                }
                break;
            }
        }

        public uint C28Read(long offset)
        {
            switch(offset)
            {
            case 0x08: return ctom;                 // CTOMIPCFLG (word 0x04)
            case 0x10: return mtoc;                 // MTOCIPCSTS (word 0x08)
            case 0x48: return pumpSem;
            case 0x4C: return clkSem;
            default: return offset >= 0x18 && offset < 0x48 ? Common(offset) : 0;
            }
        }

        public void C28Write(long offset, uint value, uint mask)
        {
            value &= mask;
            switch(offset)
            {
            case 0x00: ctom |= value; Update(); break;          // CTOMIPCSET (word 0x00)
            case 0x04: ctom &= ~value; Update(); break;         // CTOMIPCCLR (word 0x02)
            case 0x0C: mtoc &= ~value; Update(); break;         // MTOCIPCACK (word 0x06)
            case 0x20: ctomCom = Merge(ctomCom, value, mask); break;
            case 0x24: ctomAddr = Merge(ctomAddr, value, mask); break;
            case 0x28: ctomDataW = Merge(ctomDataW, value, mask); break;
            case 0x3C: mtocDataR = Merge(mtocDataR, value, mask); break;
            case 0x40: bootSts = Merge(bootSts, value, mask); break;
            case 0x48: pumpSem = Semaphore(pumpSem, Merge(0, value, mask), 0x4CE7395, false); break;
            case 0x4C:
                clkSem = Semaphore(clkSem, Merge(0, value, mask), 0xE318C59, false);
                if(clocks != null)
                {
                    clocks.C28OwnsClocks = clkSem == 1;
                }
                break;
            }
        }

        private uint Common(long offset)
        {
            switch(offset)
            {
            case 0x18: return (uint)Counter();
            case 0x1C: return (uint)(Counter() >> 32);
            case 0x20: return ctomCom;
            case 0x24: return ctomAddr;
            case 0x28: return ctomDataW;
            case 0x2C: return ctomDataR;
            case 0x30: return mtocCom;
            case 0x34: return mtocAddr;
            case 0x38: return mtocDataW;
            case 0x3C: return mtocDataR;
            case 0x40: return bootSts;
            case 0x44: return bootMode;
            default: return 0;
            }
        }

        private ulong Counter()
        {
            var hz = clocks?.PllSysClk ?? 75000000UL;
            var t = machine.ElapsedVirtualTime.TimeElapsed - counterBase;
            return (ulong)(t.TotalSeconds * hz);
        }

        // C-Boot ROM: commands while the C28 waits in its boot ROM
        private void MtoCCommand()
        {
            if(C28Running || bootSts == 0 || (mtoc & 0x80000001) != 0x80000001)
            {
                return;
            }
            if(mtocCom == 0x13 && (bootMode == 1 || bootMode == 2))
            {
                mtoc &= ~0x80000001u;      // acknowledged
                Update();
                StartC28(bootMode == 1 ? 0x0UL : 0x13FFF0UL);
                return;
            }
            this.Log(LogLevel.Warning, "C-Boot ROM: command 0x{0:X} (boot mode {1}) not supported", mtocCom, bootMode);
            mtocDataR = 0x00010001;         // NAK: command not supported (health: boot started)
            mtoc &= ~1u;
            Update();
        }

        private static uint Merge(uint old, uint value, uint mask) => (old & ~mask) | value;

        private uint Semaphore(uint current, uint value, uint key, bool master)
        {
            if((value >> 4) != key)
            {
                return current;
            }
            var sem = value & 3;
            if(master)
            {
                // the M3 can set 00, 10 or 11 unless the C28 owns it
                return current == 1 ? current : (sem == 1 ? current : sem);
            }
            // the C28 can take it from 00 and release it to 00 (or 1x) when it owns it
            if(current == 0 && sem == 1)
            {
                return 1;
            }
            return current == 1 && sem != 1 ? sem : current;
        }

        private void Update()
        {
            for(var i = 0; i < 4; i++)
            {
                CtoM[i].Set((ctom & (1u << i)) != 0);
                MtoC[i].Set((mtoc & (1u << i)) != 0);
            }
        }

        private readonly IMachine machine;
        private readonly CPU.C2000 c28;
        private readonly Concerto_Clocks clocks;
        private readonly GPIO[] CtoM = new GPIO[4], MtoC = new GPIO[4];
        private TimeInterval counterBase;
        private uint ctom, mtoc, ctomCom, ctomAddr, ctomDataW, ctomDataR, mtocCom, mtocAddr, mtocDataW, mtocDataR;
        private uint bootSts, bootMode, pumpSem, clkSem;
    }

    /// <summary>
    /// C28 system control at word 0x7010 (SPRUH22 1.13.7, 0x20 words): CLKCTL (timer 2 clock), PCLKCR0-3
    /// clock gates (0: HRPWM, TBCLKSYNC, I2C, SPI, SCI, McBSP; 1: ePWM1-8, eCAP1-6, eQEP1-2; 2: ePWM9,
    /// eQEP3; 3: CPU timers, DMA), HISPCP, LOSPCP (LSPCLK = SYSCLK / 2n, reset 4), LPMCR0, CWIR, CRESC.
    /// SYSCLKOUT is the C28 clock of <see cref="Concerto_Clocks"/>. EALLOW-protected.
    /// </summary>
    public class Concerto_C28SysCtrl : C2000_Peripheral, IC2000_System
    {
        public Concerto_C28SysCtrl(IMachine machine, Concerto_Clocks clocks, CPU.C2000 cpu = null) : base(machine, 0x20)
        {
            this.clocks = clocks;
            clocks.ClockChanged += () => ClockChanged?.Invoke();
            if(cpu != null)
            {
                cpu.Idle += () => SetPower((lpmcr0 & 3) == 0 ? C2000_PowerMode.Idle : C2000_PowerMode.Standby);
                cpu.Woken += () => SetPower(C2000_PowerMode.Run);
            }
            Reset();
        }

        public ulong SysClk => clocks.C28Clk;
        public ulong LspClk => lospcp == 0 ? SysClk : SysClk / (2UL * lospcp);
        public ulong OscClk => clocks.OscClk;
        public event Action ClockChanged;
        public C2000_PowerMode PowerMode { get; private set; }
        public event Action<C2000_PowerMode> PowerChanged;
        public bool TimeBaseSync => Bit(pclkcr[0], 2);
        public event Action TimeBaseSyncChanged;

        public bool ClockEnabled(int register, int bit)
        {
            return register < 0 || register > 3 || Bit(pclkcr[register], bit);
        }

        public override void Reset()
        {
            clkctl = 0;
            pclkcr[0] = pclkcr[1] = pclkcr[2] = 0;
            pclkcr[3] = 0x0700;     // CPU timers 0-2
            hispcp = 1;
            lospcp = 2;
            lpmcr0 = 0x00FC;
            cwir = 0;
            PowerMode = C2000_PowerMode.Run;
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x02: return clkctl;
            case 0x09: return pclkcr[2];
            case 0x0A: return hispcp;
            case 0x0B: return lospcp;
            case 0x0C: return pclkcr[0];
            case 0x0D: return pclkcr[1];
            case 0x0E: return lpmcr0;
            case 0x10: return pclkcr[3];
            case 0x1B: return cwir;
            case 0x1C: return crescRead();
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(!Eallow)
            {
                return;
            }
            switch(word)
            {
            case 0x02: clkctl = (ushort)(value & 0xF8); break;
            case 0x09: pclkcr[2] = (ushort)(value & 0x101); break;
            case 0x0A: hispcp = (ushort)(value & 7); ClockChanged?.Invoke(); break;
            case 0x0B: lospcp = (ushort)(value & 7); ClockChanged?.Invoke(); break;
            case 0x0C:
            {
                var sync = TimeBaseSync;
                pclkcr[0] = (ushort)(value & 0x1515);
                if(sync != TimeBaseSync)
                {
                    TimeBaseSyncChanged?.Invoke();
                }
                break;
            }
            case 0x0D: pclkcr[1] = (ushort)(value & 0xFFFF); break;
            case 0x0E: lpmcr0 = (ushort)(value & 0x80FF); break;
            case 0x10: pclkcr[3] = (ushort)(value & 0x0F00); break;
            case 0x1B: cwir = (ushort)(value & 3); break;
            case 0x1C: cresc &= value; break;
            }
        }

        private ushort crescRead() => cresc;

        private void SetPower(C2000_PowerMode mode)
        {
            if(mode != PowerMode)
            {
                PowerMode = mode;
                PowerChanged?.Invoke(mode);
            }
        }

        private readonly Concerto_Clocks clocks;
        private readonly ushort[] pclkcr = new ushort[4];
        private ushort clkctl, hispcp, lospcp, lpmcr0, cwir;
        private ushort cresc = 0x0008;      // POR
    }
    /// <summary>
    /// Analog subsystem control at C28 word 0x1700 (SPRUH22 10.3.12, 0x80 words): INTOVF/INTOVFCLR, CLOCK,
    /// CCIBSTATUS (ACIB ready), CCLKCTL (ADC clock enables), TRIGOVF/TRIGOVFCLR and TRIG1SEL-TRIG8SEL.
    /// GPIO input k (1-31) is trigger source k of the TRIGxSEL table (1-3 CPU timers 0-2, 4 ADCEXTTRIG,
    /// 5 + 3(n-1) / 6 + 3(n-1) / 7 + 3(n-1) ePWMn SOCA / SOCB / SYNC); a rising edge pulses output TRIGx
    /// for every TRIGxSEL that selects it (connect TRIGx to both ADCs' input 4 + x, ADCTRIGx).
    /// EALLOW-protected.
    /// </summary>
    public class Concerto_AnalogCtrl : C2000_Peripheral, IGPIOReceiver, INumberedGPIOOutput
    {
        public Concerto_AnalogCtrl(IMachine machine) : base(machine, 0x80)
        {
            var d = new Dictionary<int, IGPIO>();
            for(var i = 1; i <= 8; i++)
            {
                d[i] = new GPIO();
            }
            Connections = d;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public override void Reset()
        {
            Array.Clear(trigsel, 0, 8);
            cclkctl = 0;
            intovf = trigovf = 0;
            clock = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(!value || number < 1 || number > 31)
            {
                return;
            }
            for(var i = 0; i < 8; i++)
            {
                if(trigsel[i] == number)
                {
                    Connections[i + 1].Blink();
                }
            }
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x10: return intovf;
            case 0x40: return clock;
            case 0x41: return 1;        // CCIBSTATUS: ACIB ready
            case 0x42: return cclkctl;
            case 0x50: return trigovf;
            default:
                return word >= 0x70 && word < 0x78 ? trigsel[word - 0x70] : (ushort)0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0x11: intovf &= (ushort)~value; return;
            case 0x51: trigovf &= (ushort)~value; return;
            }
            if(!Eallow)
            {
                return;
            }
            switch(word)
            {
            case 0x40: clock = (ushort)(value & 1); break;
            case 0x42: cclkctl = value; break;
            default:
                if(word >= 0x70 && word < 0x78 && clock == 0)
                {
                    trigsel[word - 0x70] = (ushort)(value & 0x1F);
                }
                break;
            }
        }

        private readonly ushort[] trigsel = new ushort[8];
        private ushort cclkctl, intovf, trigovf, clock;
    }

    /// <summary>
    /// Register storage for blocks without a behavioural model (flash control and ECC logs, RAM
    /// configuration and error logs, CSM, EPI, EMAC, USB): 32-bit registers that read back what was
    /// written, with reset values ("offset=value,...", hex). Shared blocks are visible to the C28 through a
    /// <see cref="Concerto_C28Window"/>.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_Registers : IDoubleWordPeripheral, IKnownSize, IConcertoC28View
    {
        public Concerto_Registers(long size = 0x1000, string resetValues = "")
        {
            Size = size;
            foreach(var item in resetValues.Split(new[] { ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var kv = item.Split('=');
                defaults[Convert.ToInt64(kv[0].Trim(), 16)] = Convert.ToUInt32(kv[1].Trim(), 16);
            }
            Reset();
        }

        public long Size { get; }

        public void Reset()
        {
            values.Clear();
            foreach(var kv in defaults)
            {
                values[kv.Key] = kv.Value;
            }
        }

        public uint ReadDoubleWord(long offset) => values.TryGetValue(offset & ~3L, out var v) ? v : 0;
        public void WriteDoubleWord(long offset, uint value) => values[offset & ~3L] = value;
        public uint C28Read(long offset) => ReadDoubleWord(offset);
        public void C28Write(long offset, uint value, uint mask) => WriteDoubleWord(offset, (ReadDoubleWord(offset) & ~mask) | (value & mask));

        private readonly Dictionary<long, uint> values = new Dictionary<long, uint>(), defaults = new Dictionary<long, uint>();
    }

    /// <summary>
    /// M3 RAM configuration (SPRUH22 5.2.1, 0x400FB200; the C28 reads it through <c>Concerto_C28Window</c>,
    /// where CSxMSEL lines up with MSxMSEL): register storage, plus RAM initialisation: writing a RAMINIT bit
    /// (even bits of CxRTESTINIT1 0x40, MSxRTESTINIT1 0x50, MTOCCRTESTINIT1 0x60) sets the matching INITDONE
    /// bit (CxRINITDONE1 0x70, MSxRINITDONE1 0x78, MTOCRINITDONE 0x88) at once; RAMINIT bits read 0. The RAM
    /// contents are not cleared.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Concerto_RAMConfig : IDoubleWordPeripheral, IKnownSize, IConcertoC28View
    {
        public long Size => 0x200;

        public void Reset()
        {
            values.Clear();
        }

        public uint ReadDoubleWord(long offset) => values.TryGetValue(offset & ~3L, out var v) ? v : 0;

        public void WriteDoubleWord(long offset, uint value)
        {
            offset &= ~3L;
            long done;
            switch(offset)
            {
            case 0x40: done = 0x70; break;
            case 0x50: done = 0x78; break;
            case 0x60: done = 0x88; break;
            case 0x70: case 0x78: case 0x88: return;     // read-only
            default: values[offset] = value; return;
            }
            values[offset] = value & ~0x55555555u;
            values[done] = ReadDoubleWord(done) | (value & 0x55555555u);
        }

        public uint C28Read(long offset) => ReadDoubleWord(offset);
        public void C28Write(long offset, uint value, uint mask) => WriteDoubleWord(offset, (ReadDoubleWord(offset) & ~mask) | (value & mask));

        private readonly Dictionary<long, uint> values = new Dictionary<long, uint>();
    }

    /// <summary>
    /// Stand-in for the M-Boot ROM (SPRUH22 6.4), written into <c>memory</c> (the ROM at 0x0, dual-mapped at
    /// 0x01000000) on every reset: the vector table (initial SP 0x20004000, reset 0x41, other exceptions a
    /// loop at 0x5B) and boot-to-flash code that unlocks MWRALLOW, releases the C28 and the analog
    /// subsystem (CRESCNF = 0x30000), locks MWRALLOW again and branches to the flash entry 0x00200030.
    /// The real ROM's boot mode pins, peripheral loaders and RAM initialisation are not reproduced.
    /// </summary>
    public class Concerto_MBootROM : IPeripheral
    {
        public Concerto_MBootROM(MappedMemory memory)
        {
            this.memory = memory;
            Reset();
        }

        public void Reset()
        {
            var image = new byte[0x68];
            void Word(int at, uint v)
            {
                image[at] = (byte)v; image[at + 1] = (byte)(v >> 8); image[at + 2] = (byte)(v >> 16); image[at + 3] = (byte)(v >> 24);
            }
            Word(0x00, 0x20004000);
            Word(0x04, 0x00000041);
            for(var v = 2; v < 16; v++)
            {
                Word(4 * v, 0x0000005B);
            }
            Array.Copy(Stub, 0, image, 0x40, Stub.Length);
            image[0x5A] = 0xFE;     // b . (default exception handler)
            image[0x5B] = 0xE7;
            memory.WriteBytes(0, image, 0, image.Length);
        }

        // arm-none-eabi-as: MWRALLOW = 0xA5A5A5A5; CRESCNF = 0x30000; MWRALLOW = 0; bx 0x00200031
        private static readonly byte[] Stub =
        {
            0x06, 0x48, 0x4f, 0xf0, 0xa5, 0x31, 0x01, 0x60, 0x05, 0x48, 0x4f, 0xf4,
            0x40, 0x31, 0x01, 0x60, 0x02, 0x48, 0x00, 0x21, 0x01, 0x60, 0x03, 0x48,
            0x00, 0x47, 0x00, 0x00, 0x80, 0xb9, 0x0f, 0x40, 0xc0, 0xb8, 0x0f, 0x40,
            0x31, 0x00, 0x20, 0x00
        };

        private readonly MappedMemory memory;
    }

    /// <summary>
    /// Stand-in for the C28 analog subsystem functions of the C-Boot ROM (SPRUH22 10.5.1), written when the
    /// platform is created (MappedMemory keeps its contents over machine resets, so they survive): C28 code at word 0x3F8100 of <c>bootRom</c> (the C-Boot ROM at 0x3F8000) and the function
    /// pointers in <c>otp</c> (TI OTP at word 0x240000) that F28M35x_GlobalPrototypes.h calls through:
    /// AnalogClockEnable (0x240214), AnalogClockDisable (0x240216), ReadAnalogClockStatus (0x240218),
    /// InitAnalogSystemClock (0x24021E, returns 0xA005) and Device_Cal (0x240220, returns at once).
    /// AnalogConfig1/2 are kept at words 0x3F80F0/0x3F80F1; enabling succeeds at once (returns 0).
    /// The ADC trim values that the real Device_Cal loads are not modelled.
    /// </summary>
    public class Concerto_CBootROM : IPeripheral
    {
        public Concerto_CBootROM(MappedMemory bootRom, MappedMemory otp)
        {
            this.bootRom = bootRom;
            this.otp = otp;
            Reset();
        }

        public void Reset()
        {
            void Words(MappedMemory m, long word, ushort[] w)
            {
                var b = new byte[2 * w.Length];
                for(var i = 0; i < w.Length; i++)
                {
                    b[2 * i] = (byte)w[i];
                    b[2 * i + 1] = (byte)(w[i] >> 8);
                }
                m.WriteBytes(2 * word, b, 0, b.Length);
            }
            // erased OTP (the first write allocates the memory zero-filled; the Flash API reads the TI OTP
            // settings at word 0x2400A8 and accepts the erased values)
            var erased = new byte[otp.Size];
            for(var i = 0; i < erased.Length; i++)
            {
                erased[i] = 0xFF;
            }
            otp.WriteBytes(0, erased, 0, erased.Length);
            Words(bootRom, 0x0F0, new ushort[] { 0, 0 });
            Words(bootRom, 0x100, Stub);
            var table = new ushort[0x0E];
            void Pointer(int word, uint target)
            {
                table[word - 0x14] = (ushort)target;
                table[word - 0x14 + 1] = (ushort)(target >> 16);
            }
            Pointer(0x14, 0x3F8100);
            Pointer(0x16, 0x3F8109);
            Pointer(0x18, 0x3F8113);
            Pointer(0x1E, 0x3F811B);
            Pointer(0x20, 0x3F811E);
            Words(otp, 0x214, table);
        }

        // cl2000/asm2000 (tools/concerto/README.md): enable/disable OR/AND the mask into the selected
        // AnalogConfig word, read returns it, init returns 0xA005, Device_Cal returns
        private static readonly ushort[] Stub =
        {
            0x8f3f, 0x80f0, 0x5201, 0x6103, 0x8f3f, 0x80f1, 0x99c4, 0x9a00, 0x0006,
            0x8f3f, 0x80f0, 0x5201, 0x6103, 0x8f3f, 0x80f1, 0xff5f, 0xc1c4, 0x9a00, 0x0006,
            0x8f3f, 0x80f0, 0x5201, 0x6103, 0x8f3f, 0x80f1, 0x92c4, 0x0006,
            0x28a9, 0xa005, 0x0006,
            0x0006
        };

        private readonly MappedMemory bootRom, otp;
    }
}
