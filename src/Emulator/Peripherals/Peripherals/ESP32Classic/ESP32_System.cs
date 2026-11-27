//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
// System blocks of the classic ESP32 (ESP32-D0WD / -D0WDQ6, dual Xtensa LX6): DPORT with the interrupt matrix,
// APP CPU control and clock selection, the flash MMU and cache windows, the external SPI flash chip, RTC_CNTL
// (reset causes, RTC timer, RTC watchdog, store registers), eFuse block 0, the timer groups (64-bit timers,
// LACT timer behind esp_timer, MWDT, RTC slow-clock calibration) and the SHA accelerator.
//
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.ESP8266;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.ESP32Classic
{
    /// <summary>Interrupt sources of the ESP32 interrupt matrix (TRM table "Peripheral interrupt sources").</summary>
    public static class ESP32_Source
    {
        public const int TG0_T0 = 14, TG0_T1 = 15, TG0_WDT = 16, TG0_LACT = 17, TG1_T0 = 18, TG1_T1 = 19, TG1_WDT = 20,
            TG1_LACT = 21, GPIO = 22, GPIO_NMI = 23, FROM_CPU0 = 24, SPI0 = 28, SPI1 = 29, SPI2 = 30, SPI3 = 31,
            I2S0 = 32, I2S1 = 33, UART0 = 34, UART1 = 35, UART2 = 36, LEDC = 43, EFUSE = 44, TWAI = 45, RTC_CORE = 46,
            RMT = 47, PCNT = 48, I2C0 = 49, I2C1 = 50, SPI1_DMA = 52, SPI2_DMA = 53, SPI3_DMA = 54, Count = 69;
    }

    /// <summary>DPORT: interrupt matrix (69 sources to 32 interrupts of each CPU), cross-CPU interrupts, APP CPU
    /// reset/clock/stall and boot address, CPU clock selection, cache control (forwarded to the flash cache) and the
    /// peripheral clock/reset enables. GPIO inputs 0..68 are the interrupt sources.</summary>
    public class ESP32_DPORT : ESP8266_Peripheral, IGPIOReceiver
    {
        public ESP32_DPORT(IMachine machine, Xtensa cpu0, Xtensa cpu1 = null) : base(machine)
        {
            this.cpu0 = cpu0;
            this.cpu1 = cpu1;
            Reset();
        }

        public override long Size => 0x1000;

        public ESP32_FlashCache Cache { get; set; }

        /// <summary>CPU clock in MHz as selected by RTC_CNTL_SOC_CLK_SEL and CPU_PER_CONF.</summary>
        public uint CpuMHz { get; private set; }

        public override void Reset()
        {
            regs.Clear();
            Array.Clear(sources, 0, sources.Length);
            Array.Clear(lineState, 0, lineState.Length);
            for(var i = 0; i < ESP32_Source.Count; i++)
            {
                regs[ProMapBase + 4 * i] = 16;
                regs[AppMapBase + 4 * i] = 16;
            }
            regs[AppCpuCtrlA] = 1;   // APP CPU held in reset
            regs[AppCpuCtrlB] = 0;
            regs[ProCacheCtrl] = 0;
            regs[AppCacheCtrl] = 0;
            regs[PeriClkEn] = 0;
            regs[PeriRstEn] = 0;
            regs[WifiClkEn] = 0xFFFCE030;
            regs[PerIpClkEn] = 0xF9C1E06F;
            socPll = false;
            appRunning = false;
            UpdateClock();
            if(cpu1 != null)
            {
                cpu1.IsHalted = true;
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= ESP32_Source.Count)
            {
                return;
            }
            sources[number] = value;
            UpdateInterrupts();
        }

        /// <summary>Called by RTC_CNTL when SOC_CLK_SEL changes (true: PLL).</summary>
        public void SetSocClockPll(bool pll)
        {
            socPll = pll;
            UpdateClock();
        }

        /// <summary>Resets and restarts the APP CPU if it is enabled (RTC_CNTL SW_APPCPU_RST).</summary>
        public void ResetAppCpu()
        {
            appRunning = false;
            UpdateAppCpu();
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case ProCacheCtrl:
            case AppCacheCtrl:
                // a requested flush completes at once
                var v = Get(offset);
                return (v & CacheFlushEna) != 0 ? v | CacheFlushDone : v;
            case ProDcacheDbug0:
            case AppDcacheDbug0:
                return 1u << 7;      // cache state: idle
            case ProIntrStatus0: return SourceBits(0);
            case ProIntrStatus0 + 4: return SourceBits(32);
            case ProIntrStatus0 + 8: return SourceBits(64);
            case AppIntrStatus0: return SourceBits(0);
            case AppIntrStatus0 + 4: return SourceBits(32);
            case AppIntrStatus0 + 8: return SourceBits(64);
            case Date: return 0x1605190;
            default:
                return Get(offset);
            }
        }

        protected override void Write(long offset, uint value)
        {
            var old = Get(offset);
            regs[offset] = value;
            switch(offset)
            {
            case AppCpuCtrlA:
            case AppCpuCtrlB:
            case AppCpuCtrlC:
                if(offset == AppCpuCtrlA && (value & 1) != 0)
                {
                    appRunning = false;
                }
                UpdateAppCpu();
                break;
            case CpuPerConf:
                UpdateClock();
                break;
            case ProCacheCtrl:
            case AppCacheCtrl:
                var cpu = offset == ProCacheCtrl ? 0 : 1;
                if(((old ^ value) & CacheEnable) != 0)
                {
                    Cache?.SetEnabled(cpu, (value & CacheEnable) != 0);
                }
                if((value & CacheFlushEna) != 0)
                {
                    Cache?.Flush(cpu);
                }
                break;
            case CpuIntrFromCpu0:
            case CpuIntrFromCpu0 + 4:
            case CpuIntrFromCpu0 + 8:
            case CpuIntrFromCpu0 + 12:
                sources[ESP32_Source.FROM_CPU0 + (int)((offset - CpuIntrFromCpu0) / 4)] = (value & 1) != 0;
                UpdateInterrupts();
                break;
            default:
                if((offset >= ProMapBase && offset < ProMapBase + 4 * ESP32_Source.Count)
                    || (offset >= AppMapBase && offset < AppMapBase + 4 * ESP32_Source.Count))
                {
                    regs[offset] = value & 0x1F;
                    UpdateInterrupts();
                }
                break;
            }
        }

        private uint Get(long offset) => regs.TryGetValue(offset, out var v) ? v : 0;

        private uint SourceBits(int first)
        {
            uint r = 0;
            for(var i = 0; i < 32 && first + i < ESP32_Source.Count; i++)
            {
                if(sources[first + i])
                {
                    r |= 1u << i;
                }
            }
            return r;
        }

        private void UpdateInterrupts()
        {
            for(var c = 0; c < 2; c++)
            {
                var cpu = c == 0 ? cpu0 : cpu1;
                if(cpu == null)
                {
                    continue;
                }
                var mapBase = c == 0 ? ProMapBase : AppMapBase;
                var lines = new bool[32];
                for(var s = 0; s < ESP32_Source.Count; s++)
                {
                    if(sources[s])
                    {
                        lines[Get(mapBase + 4 * s) & 0x1F] = true;
                    }
                }
                for(var n = 0; n < 32; n++)
                {
                    if(Array.IndexOf(InternalInterrupts, n) >= 0)
                    {
                        continue;
                    }
                    if(lines[n] == lineState[c, n])
                    {
                        continue;
                    }
                    lineState[c, n] = lines[n];
                    if(Array.IndexOf(EdgeInterrupts, n) >= 0)
                    {
                        if(lines[n])
                        {
                            cpu.OnGPIO(n, true);
                        }
                    }
                    else
                    {
                        cpu.OnGPIO(n, lines[n]);
                    }
                }
            }
        }

        private void UpdateClock()
        {
            var sel = Get(CpuPerConf) & 3;
            CpuMHz = !socPll ? 40u : sel == 0 ? 80u : sel == 1 ? 160u : 240u;
            var divider = 480u / CpuMHz;
            foreach(var cpu in new[] { cpu0, cpu1 })
            {
                if(cpu == null)
                {
                    continue;
                }
                cpu.CycleCounterDivider = divider;
                cpu.PerformanceInMips = CpuMHz;
            }
        }

        private void UpdateAppCpu()
        {
            if(cpu1 == null)
            {
                return;
            }
            var enabled = (Get(AppCpuCtrlB) & 1) != 0 && (Get(AppCpuCtrlA) & 1) == 0;
            var stalled = (Get(AppCpuCtrlC) & 1) != 0;
            if(!enabled)
            {
                appRunning = false;
                cpu1.IsHalted = true;
                return;
            }
            if(!appRunning)
            {
                // (re)start at the reset vector; the ROM sets up the core's state itself. Not cpu1.Reset(): that
                // pauses the core, and a paused core stalls time synchronisation for the whole machine.
                appRunning = true;
                cpu1.PC = ResetVector;
                cpu1.IsHalted = stalled;
                this.Log(LogLevel.Debug, "APP CPU started");
                return;
            }
            cpu1.IsHalted = stalled;
        }

        private bool socPll;
        private bool appRunning;
        private readonly Xtensa cpu0;
        private readonly Xtensa cpu1;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private readonly bool[] sources = new bool[ESP32_Source.Count];
        private readonly bool[,] lineState = new bool[2, 32];

        private static readonly int[] InternalInterrupts = { 6, 7, 11, 15, 16, 29 };
        private static readonly int[] EdgeInterrupts = { 10, 22, 28, 30 };

        private const uint ResetVector = 0x40000400;
        private const uint CacheEnable = 1u << 3, CacheFlushEna = 1u << 4, CacheFlushDone = 1u << 5;
        private const long PeriClkEn = 0x01C, PeriRstEn = 0x020;
        private const long AppCpuCtrlA = 0x02C, AppCpuCtrlB = 0x030, AppCpuCtrlC = 0x034;
        private const long CpuPerConf = 0x03C, ProCacheCtrl = 0x040, AppCacheCtrl = 0x058;
        private const long PerIpClkEn = 0x0C0, WifiClkEn = 0x0CC;
        private const long CpuIntrFromCpu0 = 0x0DC, ProIntrStatus0 = 0x0EC, AppIntrStatus0 = 0x0F8;
        private const long ProMapBase = 0x104, AppMapBase = 0x218;
        private const long ProDcacheDbug0 = 0x3F0, AppDcacheDbug0 = 0x418, Date = 0xFFC;
    }

    /// <summary>External SPI NOR flash (4 MB GD25Q32-like by default). Not on the system bus: the SPI0/SPI1
    /// controllers and the flash cache reach it. Load images with <c>LoadImage</c> (for example the Arduino
    /// <c>.merged.bin</c> at 0, or the bootloader at 0x1000, the partition table at 0x8000 and the app at 0x10000).</summary>
    public class ESP32_SpiFlash : IPeripheral
    {
        public ESP32_SpiFlash(long size = 0x400000, uint jedecId = 0x1640C8)
        {
            data = new byte[size];
            JedecId = jedecId;
            Erase(0, size);
        }

        public long Size => data.Length;

        public uint JedecId { get; set; }

        /// <summary>Raised with (offset, length) whenever program or erase changes the contents.</summary>
        public event Action<long, long> Changed;

        public void Reset()
        {
            writeEnable = false;
        }

        public void LoadImage(ReadFilePath path, long offset = 0)
        {
            var bytes = File.ReadAllBytes(path);
            if(offset < 0 || offset + bytes.Length > data.Length)
            {
                throw new RecoverableException($"Image of {bytes.Length} bytes does not fit at 0x{offset:X}");
            }
            Array.Copy(bytes, 0, data, offset, bytes.Length);
            Changed?.Invoke(offset, bytes.Length);
        }

        public void SaveImage(string path) => File.WriteAllBytes(path, data);

        public byte[] Read(long offset, int length)
        {
            var r = new byte[length];
            for(var i = 0; i < length; i++)
            {
                r[i] = data[(offset + i) % data.Length];
            }
            return r;
        }

        public void CopyTo(long offset, byte[] destination, int destinationIndex, int length)
        {
            Array.Copy(data, offset, destination, destinationIndex, length);
        }

        /// <summary>Executes one flash command; returns <paramref name="misoLength"/> bytes clocked out.</summary>
        public byte[] Execute(byte opcode, long address, byte[] mosi, int misoLength)
        {
            byte[] miso = null;
            switch(opcode)
            {
            case 0x9F: miso = new[] { (byte)JedecId, (byte)(JedecId >> 8), (byte)(JedecId >> 16) }; break;
            case 0xAB: miso = new[] { (byte)(JedecId >> 16) }; break;
            case 0x90: miso = new[] { (byte)JedecId, (byte)(JedecId >> 16) }; break;
            case 0x05: miso = new[] { (byte)((status & 0xFF) | (writeEnable ? 2u : 0)) }; break;
            case 0x35: miso = new[] { (byte)(status >> 8) }; break;
            case 0x15: miso = new[] { (byte)(status >> 16) }; break;
            case 0x06: writeEnable = true; break;
            case 0x04: writeEnable = false; break;
            case 0x50: break;
            case 0x01:
                if(mosi.Length > 0)
                {
                    status = (status & 0xFF0000) | mosi[0] | (mosi.Length > 1 ? (uint)mosi[1] << 8 : status & 0xFF00);
                }
                writeEnable = false;
                break;
            case 0x31:
                if(mosi.Length > 0)
                {
                    status = (status & 0xFF00FF) | ((uint)mosi[0] << 8);
                }
                writeEnable = false;
                break;
            case 0x11:
                if(mosi.Length > 0)
                {
                    status = (status & 0xFFFF) | ((uint)mosi[0] << 16);
                }
                writeEnable = false;
                break;
            case 0x03: case 0x0B: case 0x3B: case 0xBB: case 0x6B: case 0xEB:
                miso = Read(address, misoLength);
                break;
            case 0x02: Program(address, mosi); break;
            case 0x20: EraseIfEnabled(address & ~0xFFFL, 0x1000); break;
            case 0x52: EraseIfEnabled(address & ~0x7FFFL, 0x8000); break;
            case 0xD8: EraseIfEnabled(address & ~0xFFFFL, 0x10000); break;
            case 0x60: case 0xC7: EraseIfEnabled(0, data.Length); break;
            case 0x5A: miso = Sfdp(address, misoLength); break;
            case 0x4B: miso = Enumerable.Range(0, misoLength).Select(i => (byte)(0xE3 + i)).ToArray(); break;
            case 0xB9: case 0x66: case 0x99: case 0xFF: case 0xA3: break;
            default:
                this.Log(LogLevel.Debug, "Unhandled flash command 0x{0:X2}", opcode);
                break;
            }
            var r = new byte[misoLength];
            if(miso != null)
            {
                Array.Copy(miso, r, Math.Min(miso.Length, misoLength));
            }
            else
            {
                for(var i = 0; i < misoLength; i++)
                {
                    r[i] = 0xFF;
                }
            }
            return r;
        }

        public void Program(long address, byte[] bytes)
        {
            if(!writeEnable)
            {
                this.Log(LogLevel.Warning, "Page program at 0x{0:X} without write enable", address);
                return;
            }
            var page = address & ~0xFFL;
            for(var i = 0; i < bytes.Length; i++)
            {
                var a = page + ((address + i) & 0xFF);
                data[a % data.Length] &= bytes[i];
            }
            writeEnable = false;
            Changed?.Invoke(page, 0x100);
        }

        public void EraseIfEnabled(long address, long length)
        {
            if(!writeEnable)
            {
                this.Log(LogLevel.Warning, "Erase at 0x{0:X} without write enable", address);
                return;
            }
            Erase(address, length);
            writeEnable = false;
        }

        private void Erase(long address, long length)
        {
            for(var i = 0L; i < length; i++)
            {
                data[(address + i) % data.Length] = 0xFF;
            }
            Changed?.Invoke(address, length);
        }

        private byte[] Sfdp(long address, int length)
        {
            // minimal SFDP: header + basic parameter table with the density
            var t = new byte[0x100];
            for(var i = 0; i < t.Length; i++)
            {
                t[i] = 0xFF;
            }
            new byte[] { 0x53, 0x46, 0x44, 0x50, 0x06, 0x01, 0x00, 0xFF, 0x00, 0x06, 0x01, 0x10, 0x30, 0x00, 0x00, 0xFF }
                .CopyTo(t, 0);
            var bits = (uint)(data.Length * 8 - 1);
            new byte[] { 0xE5, 0x20, 0xF1, 0xFF, (byte)bits, (byte)(bits >> 8), (byte)(bits >> 16), (byte)(bits >> 24) }
                .CopyTo(t, 0x30);
            return Enumerable.Range(0, length).Select(i => t[(address + i) & 0xFF]).ToArray();
        }

        private bool writeEnable;
        private uint status;
        private readonly byte[] data;
    }

    /// <summary>Flash MMU tables (PRO at +0x0000, APP at +0x2000) and the cache windows. The windows are plain
    /// memories (DROM0 at 0x3F400000, IROM at 0x400C2000) that receive copies of the mapped flash pages when the
    /// PRO cache is enabled, when a table entry changes while it is enabled, and when flash contents change.</summary>
    public class ESP32_FlashCache : ESP8266_Peripheral
    {
        public ESP32_FlashCache(IMachine machine, ESP32_SPI spi, MappedMemory drom, MappedMemory irom,
            ESP32_DPORT dport = null) : base(machine)
        {
            this.spi = spi;
            this.drom = drom;
            this.irom = irom;
            if(dport != null)
            {
                dport.Cache = this;
            }
            if(spi.Flash != null)
            {
                spi.Flash.Changed += OnFlashChanged;
            }
            spi.FlashAttached += f => f.Changed += OnFlashChanged;
            Reset();
        }

        public override long Size => 0x4000;

        public override void Reset()
        {
            for(var i = 0; i < table.Length; i++)
            {
                table[i] = MmuInvalid;
            }
            for(var i = 0; i < copied.Length; i++)
            {
                copied[i] = uint.MaxValue;
            }
            enabled[0] = enabled[1] = false;
            dirtyPages.Clear();
        }

        public void SetEnabled(int cpu, bool value)
        {
            enabled[cpu] = value;
            if(value)
            {
                Refresh();
            }
        }

        public void Flush(int cpu)
        {
            if(enabled[0] || enabled[1])
            {
                Refresh();
            }
        }

        /// <summary>Flash offset a cached address maps to (-1: unmapped).</summary>
        public long Translate(uint address)
        {
            var e = EntryFor(address, out var within);
            if(e < 0 || (table[e] & MmuInvalid) != 0)
            {
                return -1;
            }
            return ((long)(table[e] & 0xFF) << 16) + within;
        }

        protected override uint Read(long offset) => table[(offset >> 2) & 0xFFF];

        protected override void Write(long offset, uint value)
        {
            var i = (int)((offset >> 2) & 0xFFF);
            table[i] = value & 0x1FF;
            if(i < Entries && (enabled[0] || enabled[1]))
            {
                RefreshEntry(i);
            }
        }

        private void OnFlashChanged(long offset, long length)
        {
            for(var p = offset >> 16; p <= (offset + length - 1) >> 16; p++)
            {
                dirtyPages.Add((int)p);
            }
            if(enabled[0] || enabled[1])
            {
                Refresh();
            }
        }

        private void Refresh()
        {
            for(var i = 0; i < Entries; i++)
            {
                RefreshEntry(i);
            }
            dirtyPages.Clear();
        }

        private void RefreshEntry(int i)
        {
            var e = table[i];
            if((e & MmuInvalid) != 0)
            {
                copied[i] = uint.MaxValue;
                return;
            }
            var page = (int)(e & 0xFF);
            if(copied[i] == e && !dirtyPages.Contains(page) || flash == null)
            {
                return;
            }
            copied[i] = e;
            if((long)page << 16 >= flash.Size)
            {
                return;
            }
            if(i < 64)
            {
                if(drom != null)
                {
                    flash.CopyTo((long)page << 16, buffer, 0, 0x10000);
                    drom.WriteBytes((long)i << 16, buffer, 0, 0x10000);
                }
                return;
            }
            if(irom == null)
            {
                return;
            }
            var vaddr = 0x40000000L + ((long)(i - 64) << 16);
            var start = Math.Max(vaddr, IromBase);
            var end = Math.Min(vaddr + 0x10000, IromBase + irom.Size);
            if(end <= start)
            {
                return;
            }
            var len = (int)(end - start);
            flash.CopyTo(((long)page << 16) + (start - vaddr), buffer, 0, len);
            irom.WriteBytes(start - IromBase, buffer, 0, len);
        }

        private static int EntryFor(uint address, out long within)
        {
            within = address & 0xFFFF;
            if(address >= 0x3F400000 && address < 0x3F800000)
            {
                return (int)((address - 0x3F400000) >> 16);
            }
            if(address >= 0x40000000 && address < 0x40400000)
            {
                return 64 + (int)((address - 0x40000000) >> 16);
            }
            return -1;
        }

        private readonly bool[] enabled = new bool[2];
        private readonly uint[] table = new uint[0x1000];
        private readonly uint[] copied = new uint[Entries];
        private readonly HashSet<int> dirtyPages = new HashSet<int>();
        private readonly byte[] buffer = new byte[0x10000];
        private ESP32_SpiFlash flash => spi.Flash;
        private readonly ESP32_SPI spi;
        private readonly MappedMemory drom;
        private readonly MappedMemory irom;

        private const int Entries = 128;
        private const uint MmuInvalid = 0x100;
        private const long IromBase = 0x400C2000;
    }

    /// <summary>RTC_CNTL: reset causes (RESET_STATE), software resets, the 48-bit RTC timer (150 kHz RC slow clock),
    /// the RTC watchdog, store registers (kept across resets), SOC clock selection and light-sleep handshake.
    /// Irq is the RTC_CORE interrupt source.</summary>
    public class ESP32_RTC_CNTL : ESP8266_Peripheral
    {
        public ESP32_RTC_CNTL(IMachine machine, ESP32_DPORT dport = null) : base(machine)
        {
            this.dport = dport;
            Irq = new GPIO();
            wdt = new LimitTimer(machine.ClockSource, SlowHz, this, "rwdt", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            wdt.LimitReached += OnWatchdogStage;
            wake = new LimitTimer(machine.ClockSource, SlowHz, this, "sleep", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            wake.LimitReached += OnWakeup;
            proCause = appCause = 1;
            Reset();
        }

        public const uint SlowHz = 150000;

        public GPIO Irq { get; }

        public override long Size => 0x400;

        /// <summary>Reset cause the PRO CPU reads after the next reset (1 power-on, 3 SW, 12 SW CPU, 16 RTC WDT...).</summary>
        public uint ResetCause => proCause;

        public override void Reset()
        {
            var keep = new Dictionary<long, uint>();
            foreach(var o in StoreOffsets)
            {
                if(regs.TryGetValue(o, out var v))
                {
                    keep[o] = v;
                }
            }
            regs.Clear();
            foreach(var kv in keep)
            {
                regs[kv.Key] = kv.Value;
            }
            regs[ClkConf] = 0x00002210;
            wdt.Enabled = false;
            wake.Enabled = false;
            wdtStage = 0;
            timeLatch = 0;
            dport?.SetSocClockPll(false);
            Irq.Unset();
        }

        /// <summary>Resets the chip like a watchdog or software reset: CPUs and peripherals restart, RAM, RTC memories
        /// and flash keep their contents and RESET_STATE reports <paramref name="cause"/>.</summary>
        public void ChipReset(uint cause)
        {
            proCause = appCause = cause;
            machine.LocalTimeSource.ExecuteInNearestSyncedState(_ =>
            {
                foreach(var p in machine.GetPeripheralsOfType<IPeripheral>().ToList())
                {
                    if(p is IMemory || p is ICPU || p is IBusController || p == this || p is ESP32_SpiFlash)
                    {
                        continue;
                    }
                    p.Reset();
                }
                Reset();
                var cpus = machine.SystemBus.GetCPUs().OfType<Xtensa>().ToList();
                foreach(var c in cpus)
                {
                    c.Reset();
                    c.PC = 0x40000400;
                }
                // the PRO CPU runs the ROM; the APP CPU stays halted until DPORT releases it, but both must be resumed
                // (a paused core stalls time synchronisation)
                foreach(var c in cpus)
                {
                    c.IsHalted = c.ProcessorId == 0xABAB;
                    c.Resume();
                }
            });
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case TimeUpdate:
                return Get(offset) | (1u << 30);    // TIME_VALID
            case Time0:
                return (uint)timeLatch;
            case Time1:
                return (uint)(timeLatch >> 32) & 0xFFFF;
            case ResetState:
                return (proCause & 0x3F) | ((appCause & 0x3F) << 6);
            case IntSt:
                return Get(IntRaw) & Get(IntEna);
            case LowPowerSt:
                return 1u << 27;   // ready for wake-up / sleep request accepted
            case Date:
                return 0x1604280;
            default:
                return Get(offset);
            }
        }

        protected override void Write(long offset, uint value)
        {
            var old = Get(offset);
            switch(offset)
            {
            case Options0:
                regs[offset] = value & ~((1u << 31) | (1u << 4) | (1u << 5));
                if((value & (1u << 31)) != 0)
                {
                    this.Log(LogLevel.Info, "Software system reset");
                    ChipReset(3);
                }
                else if((value & (1u << 5)) != 0)
                {
                    this.Log(LogLevel.Info, "Software PRO CPU reset");
                    ChipReset(12);
                }
                else if((value & (1u << 4)) != 0)
                {
                    appCause = 12;
                    dport?.ResetAppCpu();
                }
                return;
            case TimeUpdate:
                regs[offset] = value & ~(1u << 31);
                if((value & (1u << 31)) != 0)
                {
                    timeLatch = (ulong)(machine.LocalTimeSource.ElapsedVirtualTime.TotalMicroseconds * SlowHz / 1e6);
                }
                return;
            case IntClr:
                regs[IntRaw] = Get(IntRaw) & ~value;
                UpdateIrq();
                return;
            case IntEna:
                regs[offset] = value;
                UpdateIrq();
                return;
            case ClkConf:
                regs[offset] = value;
                dport?.SetSocClockPll(((value >> 27) & 3) == 1);
                return;
            case State0:
                regs[offset] = value;
                if((value & (1u << 31)) != 0 && (old & (1u << 31)) == 0)
                {
                    EnterSleep();
                }
                regs[offset] &= ~(1u << 31);
                return;
            case WdtWprotect:
                regs[offset] = value;
                return;
            }
            if(offset >= WdtConfig0 && offset <= WdtFeed && Get(WdtWprotect) != WdtKey)
            {
                return;
            }
            regs[offset] = value;
            if(offset == WdtConfig0)
            {
                RestartWatchdog();
            }
            else if(offset == WdtFeed && (value & (1u << 31)) != 0)
            {
                RestartWatchdog();
            }
        }

        private uint Get(long offset) => regs.TryGetValue(offset, out var v) ? v : 0;

        private void UpdateIrq() => Irq.Set((Get(IntRaw) & Get(IntEna)) != 0);

        private void RestartWatchdog()
        {
            wdtStage = 0;
            ArmWatchdogStage();
        }

        private void ArmWatchdogStage()
        {
            var cfg = Get(WdtConfig0);
            wdt.Enabled = false;
            if((cfg & (1u << 31)) == 0)
            {
                return;
            }
            for(; wdtStage < 4; wdtStage++)
            {
                var action = (cfg >> (28 - 3 * wdtStage)) & 7;
                if(action != 0)
                {
                    var hold = Get(WdtConfig1 + 4 * wdtStage);
                    wdt.Value = 0;
                    wdt.Limit = Math.Max(1u, hold);
                    wdt.Enabled = true;
                    return;
                }
            }
        }

        private void OnWatchdogStage()
        {
            var action = (Get(WdtConfig0) >> (28 - 3 * wdtStage)) & 7;
            this.Log(LogLevel.Warning, "RTC watchdog stage {0} expired (action {1})", wdtStage, action);
            switch(action)
            {
            case 1:
                regs[IntRaw] = Get(IntRaw) | (1u << 3);
                UpdateIrq();
                break;
            case 2:
                ChipReset(13);
                return;
            case 3:
                ChipReset(9);
                return;
            case 4:
                ChipReset(16);
                return;
            }
            wdtStage++;
            ArmWatchdogStage();
        }

        private void EnterSleep()
        {
            // light/deep sleep: wake-up by the RTC timer only (SLP_TIMER0/1 holds the target in slow-clock ticks)
            var target = ((ulong)(Get(SlpTimer1) & 0xFFFF) << 32) | Get(SlpTimer0);
            var now = (ulong)(machine.LocalTimeSource.ElapsedVirtualTime.TotalMicroseconds * SlowHz / 1e6);
            var deep = (Get(DigPwc) & (1u << 31)) != 0 || (Get(Options0) & (1u << 30)) != 0;
            this.Log(LogLevel.Info, "{0} sleep until RTC tick {1} (now {2})", deep ? "Deep" : "Light", target, now);
            sleepIsDeep = deep;
            wake.Enabled = false;
            wake.Value = 0;
            wake.Limit = target > now ? target - now : 1;
            wake.Enabled = true;
        }

        private void OnWakeup()
        {
            regs[IntRaw] = Get(IntRaw) | 1u;   // SLP_WAKEUP
            regs[WakeupState] = (Get(WakeupState) & ~(0x7FFu << 20)) | (1u << 23);  // wake cause: timer
            if(sleepIsDeep)
            {
                ChipReset(5);
            }
            UpdateIrq();
        }

        private bool sleepIsDeep;
        private int wdtStage;
        private ulong timeLatch;
        private uint proCause;
        private uint appCause;
        private readonly ESP32_DPORT dport;
        private readonly LimitTimer wdt;
        private readonly LimitTimer wake;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();

        private const uint WdtKey = 0x50D83AA1;
        private const long Options0 = 0x00, SlpTimer0 = 0x04, SlpTimer1 = 0x08, TimeUpdate = 0x0C, Time0 = 0x10,
            Time1 = 0x14, State0 = 0x18, ResetState = 0x34, WakeupState = 0x38, IntEna = 0x3C, IntRaw = 0x40,
            IntSt = 0x44, IntClr = 0x48, ClkConf = 0x70, DigPwc = 0x84, WdtConfig0 = 0x8C, WdtConfig1 = 0x90,
            WdtFeed = 0xA0, WdtWprotect = 0xA4, LowPowerSt = 0xC0, Date = 0x13C;
        private static readonly long[] StoreOffsets = { 0x4C, 0x50, 0x54, 0x58, 0xB0, 0xB4, 0xB8, 0xBC };
    }

    /// <summary>eFuse controller with block 0 programmed like a production ESP32-D0WDQ6 rev 1: factory MAC with its
    /// CRC, dual core, default SPI pads; blocks 1-3 blank. Reads and program commands complete at once.</summary>
    public class ESP32_EFUSE : ESP8266_Peripheral
    {
        public ESP32_EFUSE(IMachine machine, string mac = "24:0A:C4:12:34:56", uint chipRevision = 1) : base(machine)
        {
            Mac = mac;
            ChipRevision = chipRevision;
            Reset();
        }

        public override long Size => 0x200;

        public string Mac
        {
            get => string.Join(":", macBytes.Select(b => b.ToString("X2")));
            set
            {
                var parts = value.Split(':');
                if(parts.Length != 6)
                {
                    throw new RecoverableException("MAC must be six hex bytes separated by ':'");
                }
                macBytes = parts.Select(p => Convert.ToByte(p, 16)).ToArray();
                Reset();
            }
        }

        public uint ChipRevision { get; set; }

        public override void Reset()
        {
            regs.Clear();
            // MAC: bytes stored in reverse display order; CRC8 over the display order
            var stored = macBytes.Reverse().ToArray();
            regs[0x04] = (uint)(stored[0] | stored[1] << 8 | stored[2] << 16 | stored[3] << 24);
            regs[0x08] = (uint)(stored[4] | stored[5] << 8) | ((uint)Crc8(macBytes) << 16);
            regs[0x0C] = ChipRevision >= 1 ? 1u << 15 : 0;        // CHIP_VER_REV1, package D0WDQ6, dual core
            regs[0x10] = 0;
            regs[0x14] = ChipRevision >= 2 ? 1u << 20 : 0;         // CHIP_VER_REV2
            regs[0x18] = 0;
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x104: return 0;   // CMD: done
            case 0x1FC: return 0x16042000;
            default:
                return regs.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            if(offset < 0x1C || (offset >= 0x38 && offset < 0x98))
            {
                return;   // read registers
            }
            regs[offset] = value;
        }

        public static byte Crc8(IEnumerable<byte> bytes)
        {
            byte crc = 0;
            foreach(var x in bytes)
            {
                var b = x;
                for(var i = 0; i < 8; i++)
                {
                    var mix = (crc ^ b) & 1;
                    crc >>= 1;
                    if(mix != 0)
                    {
                        crc ^= 0x8C;
                    }
                    b >>= 1;
                }
            }
            return crc;
        }

        private byte[] macBytes;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
    }

    /// <summary>Timer group: two 64-bit general-purpose timers, the LACT timer (esp_timer), the main watchdog and
    /// the RTC slow-clock calibration. Interrupt outputs T0/T1/Wdt/Lact are the level sources.</summary>
    public class ESP32_TIMG : ESP8266_Peripheral
    {
        public ESP32_TIMG(IMachine machine, ESP32_RTC_CNTL rtc = null, ulong apbFrequency = 80000000) : base(machine)
        {
            this.rtc = rtc;
            T0 = new GPIO();
            T1 = new GPIO();
            Wdt = new GPIO();
            Lact = new GPIO();
            for(var i = 0; i < 3; i++)
            {
                var j = i;
                timers[i] = new ComparingTimer(machine.ClockSource, apbFrequency, this, $"t{i}", enabled: false,
                    eventEnabled: true, divider: 2);
                timers[i].CompareReached += () => OnAlarm(j);
            }
            wdt = new LimitTimer(machine.ClockSource, apbFrequency, this, "wdt", limit: 1,
                direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true);
            wdt.LimitReached += OnWatchdogStage;
            Reset();
        }

        public GPIO T0 { get; }
        public GPIO T1 { get; }
        public GPIO Wdt { get; }
        public GPIO Lact { get; }

        public override long Size => 0x1000;

        public override void Reset()
        {
            regs.Clear();
            for(var i = 0; i < 3; i++)
            {
                timers[i].Enabled = false;
                timers[i].Value = 0;
                timers[i].Divider = 2;
                timers[i].Compare = ulong.MaxValue;
                latch[i] = 0;
                regs[Cfg[i]] = (1u << 30) | (1u << 29) | (1u << 13);  // increase, autoreload, divider 1
            }
            regs[WdtConfig0] = 0x0004C000;
            regs[WdtConfig1] = 1u << 16;
            regs[WdtConfig2] = 26000000;
            regs[WdtConfig3] = 0x7FFFFFF;
            regs[WdtConfig4] = 0xFFFFF;
            regs[WdtConfig5] = 0xFFFFF;
            regs[RtcCaliCfg] = 0x00013000;
            wdt.Enabled = false;
            wdtStage = 0;
            UpdateIrqs();
        }

        protected override uint Read(long offset)
        {
            for(var i = 0; i < 3; i++)
            {
                if(offset == Lo[i])
                {
                    return (uint)latch[i];
                }
                if(offset == Hi[i])
                {
                    return (uint)(latch[i] >> 32);
                }
                if(offset == Alarm[i])
                {
                    return (uint)timers[i].Compare;
                }
                if(offset == Alarm[i] + 4)
                {
                    return (uint)(timers[i].Compare >> 32);
                }
            }
            switch(offset)
            {
            case IntSt: return Get(IntRaw) & Get(IntEna);
            case RtcCaliCfg1: return calValue << 7;
            case Date: return 0x16042000;
            default: return Get(offset);
            }
        }

        protected override void Write(long offset, uint value)
        {
            for(var i = 0; i < 3; i++)
            {
                if(offset == Cfg[i])
                {
                    regs[offset] = value;
                    var div = (value >> 13) & 0xFFFF;
                    timers[i].Divider = div == 0 ? 65536u : div == 1 ? 2u : div;
                    timers[i].Enabled = (value & (1u << 31)) != 0;
                    if((value & (1u << 30)) == 0 && timers[i].Enabled)
                    {
                        this.Log(LogLevel.Warning, "Timer {0}: down-counting is not supported", i);
                    }
                    return;
                }
                if(offset == Update[i])
                {
                    latch[i] = timers[i].Value;
                    return;
                }
                if(offset == Alarm[i])
                {
                    timers[i].Compare = (timers[i].Compare & 0xFFFFFFFF00000000UL) | value;
                    return;
                }
                if(offset == Alarm[i] + 4)
                {
                    timers[i].Compare = (timers[i].Compare & 0xFFFFFFFFUL) | ((ulong)value << 32);
                    return;
                }
                if(offset == Load[i])
                {
                    timers[i].Value = ((ulong)Get(LoadLo[i] + 4) << 32) | Get(LoadLo[i]);
                    return;
                }
            }
            switch(offset)
            {
            case IntClr:
                regs[IntRaw] = Get(IntRaw) & ~value;
                UpdateIrqs();
                return;
            case IntEna:
                regs[offset] = value;
                UpdateIrqs();
                return;
            case WdtWprotect:
                regs[offset] = value;
                return;
            case RtcCaliCfg:
                regs[offset] = value & ~(1u << 15);
                if((value & (1u << 31)) != 0)
                {
                    Calibrate(value);
                }
                return;
            }
            if(offset >= WdtConfig0 && offset <= WdtFeed)
            {
                if(Get(WdtWprotect) != WdtKey)
                {
                    return;
                }
                regs[offset] = value;
                if(offset == WdtConfig0 || offset == WdtFeed)
                {
                    wdtStage = 0;
                    ArmWatchdogStage();
                }
                return;
            }
            regs[offset] = value;
        }

        private uint Get(long offset) => regs.TryGetValue(offset, out var v) ? v : 0;

        private void Calibrate(uint cfg)
        {
            // XTAL (40 MHz) cycles counted over MAX slow-clock cycles of the selected clock
            var max = (cfg >> 16) & 0x7FFF;
            var sel = (cfg >> 13) & 3;
            var slowHz = sel == 1 ? 8500000.0 / 256 : sel == 2 ? 32768.0 : ESP32_RTC_CNTL.SlowHz;
            calValue = (uint)Math.Min(0x1FFFFFF, max * 40000000.0 / slowHz);
            regs[RtcCaliCfg] = cfg | (1u << 15);
        }

        private void OnAlarm(int i)
        {
            var cfg = Get(Cfg[i]);
            if((cfg & (1u << 10)) == 0)
            {
                return;
            }
            regs[Cfg[i]] = cfg & ~(1u << 10);    // ALARM_EN clears on the alarm
            if((cfg & (1u << 29)) != 0)
            {
                timers[i].Value = ((ulong)Get(LoadLo[i] + 4) << 32) | Get(LoadLo[i]);
            }
            regs[IntRaw] = Get(IntRaw) | (i == 2 ? 8u : 1u << i);
            UpdateIrqs();
        }

        private void UpdateIrqs()
        {
            var st = Get(IntRaw) & Get(IntEna);
            T0.Set((st & 1) != 0);
            T1.Set((st & 2) != 0);
            Wdt.Set((st & 4) != 0);
            Lact.Set((st & 8) != 0);
        }

        private void ArmWatchdogStage()
        {
            var cfg = Get(WdtConfig0);
            wdt.Enabled = false;
            if((cfg & (1u << 31)) == 0)
            {
                return;
            }
            var prescale = Math.Max(1u, Get(WdtConfig1) >> 16);
            for(; wdtStage < 4; wdtStage++)
            {
                var action = (cfg >> (29 - 2 * wdtStage)) & 3;
                if(action != 0)
                {
                    wdt.Value = 0;
                    wdt.Divider = prescale;
                    wdt.Limit = Math.Max(1u, Get(WdtConfig2 + 4 * wdtStage));
                    wdt.Enabled = true;
                    return;
                }
            }
        }

        private void OnWatchdogStage()
        {
            var action = (Get(WdtConfig0) >> (29 - 2 * wdtStage)) & 3;
            this.Log(LogLevel.Warning, "Watchdog stage {0} expired (action {1})", wdtStage, action);
            if(action == 1)
            {
                regs[IntRaw] = Get(IntRaw) | 4;
                UpdateIrqs();
            }
            else if(action >= 2)
            {
                rtc?.ChipReset(action == 2 ? 11u : 7u);
                return;
            }
            wdtStage++;
            ArmWatchdogStage();
        }

        private int wdtStage;
        private uint calValue;
        private readonly ESP32_RTC_CNTL rtc;
        private readonly ComparingTimer[] timers = new ComparingTimer[3];
        private readonly ulong[] latch = new ulong[3];
        private readonly LimitTimer wdt;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();

        private static readonly long[] Cfg = { 0x00, 0x24, 0x70 };
        private static readonly long[] Lo = { 0x04, 0x28, 0x78 };
        private static readonly long[] Hi = { 0x08, 0x2C, 0x7C };
        private static readonly long[] Update = { 0x0C, 0x30, 0x80 };
        private static readonly long[] Alarm = { 0x10, 0x34, 0x84 };
        private static readonly long[] LoadLo = { 0x18, 0x3C, 0x8C };
        private static readonly long[] Load = { 0x20, 0x44, 0x94 };
        private const uint WdtKey = 0x50D83AA1;
        private const long WdtConfig0 = 0x48, WdtConfig1 = 0x4C, WdtConfig2 = 0x50, WdtConfig3 = 0x54,
            WdtConfig4 = 0x58, WdtConfig5 = 0x5C, WdtFeed = 0x60, WdtWprotect = 0x64, RtcCaliCfg = 0x68,
            RtcCaliCfg1 = 0x6C, IntEna = 0x98, IntRaw = 0x9C, IntSt = 0xA0, IntClr = 0xA4, Date = 0xF8;
    }

    /// <summary>SHA accelerator (SHA-256; text registers at 0x00..0x7C, START/CONTINUE/LOAD/BUSY at 0x90..0x9C).
    /// Message words are written big-endian; after LOAD the digest words are in the text registers.</summary>
    public class ESP32_SHA : ESP8266_Peripheral
    {
        public ESP32_SHA(IMachine machine) : base(machine)
        {
            Reset();
        }

        public override long Size => 0x100;

        public override void Reset()
        {
            Array.Clear(text, 0, text.Length);
            Array.Copy(Sha256Init, state, 8);
        }

        protected override uint Read(long offset)
        {
            if(offset < 0x80)
            {
                return text[offset / 4];
            }
            return 0;   // BUSY registers: idle
        }

        protected override void Write(long offset, uint value)
        {
            if(offset < 0x80)
            {
                text[offset / 4] = value;
                return;
            }
            switch(offset)
            {
            case 0x90:   // SHA256_START
                Array.Copy(Sha256Init, state, 8);
                blocks = 0;
                inputSum = 0;
                Compress();
                break;
            case 0x94:   // SHA256_CONTINUE
                Compress();
                break;
            case 0x98:   // SHA256_LOAD
                Array.Copy(state, text, 8);
                this.Log(LogLevel.Debug, "SHA-256 of {0} blocks (input sum 0x{1:X16}): {2:X8}", blocks, inputSum, state[0]);
                break;
            default:
                if(offset >= 0x80 && offset < 0xC0 && (offset & 0xC) != 0xC)
                {
                    this.Log(LogLevel.Warning, "Only SHA-256 is modelled (write to 0x{0:X})", offset);
                }
                break;
            }
        }

        private void Compress()
        {
            var w = new uint[64];
            Array.Copy(text, w, 16);
            blocks++;
            for(var i = 0; i < 16; i++)
            {
                inputSum = inputSum * 31 + w[i];
            }
            if(blocks % 512 == 0)
            {
                this.Log(LogLevel.Noisy, "SHA block {0}: input sum 0x{1:X16}", blocks, inputSum);
            }
            for(var i = 16; i < 64; i++)
            {
                var s0 = Ror(w[i - 15], 7) ^ Ror(w[i - 15], 18) ^ (w[i - 15] >> 3);
                var s1 = Ror(w[i - 2], 17) ^ Ror(w[i - 2], 19) ^ (w[i - 2] >> 10);
                w[i] = w[i - 16] + s0 + w[i - 7] + s1;
            }
            uint a = state[0], b = state[1], c = state[2], d = state[3], e = state[4], f = state[5], g = state[6], h = state[7];
            for(var i = 0; i < 64; i++)
            {
                var t1 = h + (Ror(e, 6) ^ Ror(e, 11) ^ Ror(e, 25)) + ((e & f) ^ (~e & g)) + K[i] + w[i];
                var t2 = (Ror(a, 2) ^ Ror(a, 13) ^ Ror(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
                h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
            }
            state[0] += a; state[1] += b; state[2] += c; state[3] += d;
            state[4] += e; state[5] += f; state[6] += g; state[7] += h;
        }

        private static uint Ror(uint x, int n) => (x >> n) | (x << (32 - n));

        private int blocks;
        private ulong inputSum;
        private readonly uint[] text = new uint[32];
        private readonly uint[] state = new uint[8];

        private static readonly uint[] Sha256Init =
        {
            0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19
        };
        private static readonly uint[] K =
        {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
            0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
            0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
            0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
            0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
            0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
            0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
            0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2
        };
    }

    /// <summary>AES accelerator: key words at 0x10..0x2C, one 16-byte block in the text words at 0x30..0x3C (bytes
    /// in memory order, as ESP-IDF copies them), MODE 0/1/2 encrypt with a 128/192/256-bit key, 4/5/6 decrypt.
    /// START transforms the block in place at once; IDLE always reads 1.</summary>
    public class ESP32_AES : ESP8266_Peripheral
    {
        public ESP32_AES(IMachine machine) : base(machine)
        {
            Reset();
        }

        public override long Size => 0x100;

        public int Blocks { get; private set; }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            Blocks = 0;
        }

        protected override uint Read(long offset)
        {
            if(offset == 0x04)
            {
                return 1;   // idle
            }
            return offset < 0x100 ? regs[offset / 4] : 0;
        }

        protected override void Write(long offset, uint value)
        {
            if(offset >= 0x100)
            {
                return;
            }
            if(offset == 0x00)
            {
                if((value & 1) != 0)
                {
                    Transform();
                }
                return;
            }
            regs[offset / 4] = value;
        }

        private void Transform()
        {
            var mode = regs[0x08 / 4] & 7;
            var keyBytes = 16 + 8 * (int)(mode & 3);
            if((mode & 3) == 3)
            {
                this.Log(LogLevel.Warning, "Invalid AES mode {0}", mode);
                return;
            }
            var key = new byte[keyBytes];
            for(var i = 0; i < keyBytes; i++)
            {
                key[i] = (byte)(regs[0x10 / 4 + i / 4] >> (8 * (i & 3)));
            }
            var block = new byte[16];
            for(var i = 0; i < 16; i++)
            {
                block[i] = (byte)(regs[0x30 / 4 + i / 4] >> (8 * (i & 3)));
            }
            byte[] result;
            using(var aes = System.Security.Cryptography.Aes.Create())
            {
                aes.Key = key;
                result = (mode & 4) == 0
                    ? aes.EncryptEcb(block, System.Security.Cryptography.PaddingMode.None)
                    : aes.DecryptEcb(block, System.Security.Cryptography.PaddingMode.None);
            }
            for(var w = 0; w < 4; w++)
            {
                regs[0x30 / 4 + w] = (uint)(result[4 * w] | result[4 * w + 1] << 8 | result[4 * w + 2] << 16 | result[4 * w + 3] << 24);
            }
            Blocks++;
        }

        private readonly uint[] regs = new uint[0x40];
    }
}
