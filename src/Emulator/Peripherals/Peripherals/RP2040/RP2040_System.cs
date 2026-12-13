//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.RP2040
{
    /// <summary>
    /// Base of the RP2040 APB/AHB peripherals (datasheet 2.1.2): every register block is 4 KiB and is mirrored at
    /// +0x1000 (XOR), +0x2000 (SET) and +0x3000 (CLR). Subclasses see one write call with a mask of the bits the
    /// access changes: a plain write has mask 0xFFFFFFFF, an alias write changes only the bits set in the written
    /// value (set: to 1, clear: to 0, xor: inverted). Write-1-to-clear and strobe bits act on value &amp; mask.
    /// As on the APB bridge, an 8- or 16-bit write is replicated across the whole 32-bit register (2.1.4).
    /// </summary>
    public abstract class RP2040_Peripheral : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        protected RP2040_Peripheral(IMachine machine, int resetBit = -1)
        {
            this.machine = machine;
            ResetBit = resetBit;
        }

        public virtual long Size => 0x4000;
        /// <summary>Bit of RESETS.RESET that holds this block in reset (-1: none).</summary>
        public int ResetBit { get; }

        public abstract void Reset();

        public uint ReadDoubleWord(long offset)
        {
            return Read(offset & 0xFFF);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var off = offset & 0xFFF;
            switch((offset >> 12) & 3)
            {
            case 0:
                Write(off, value, 0xFFFFFFFF);
                break;
            case 1:
                Write(off, ~Peek(off), value);
                break;
            case 2:
                Write(off, 0xFFFFFFFF, value);
                break;
            default:
                Write(off, 0, value);
                break;
            }
        }

        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 2)));
        public void WriteByte(long offset, byte value) => WriteDoubleWord(offset & ~3L, value * 0x01010101u);
        public void WriteWord(long offset, ushort value) => WriteDoubleWord(offset & ~3L, value * 0x00010001u);

        protected abstract uint Read(long offset);
        protected abstract void Write(long offset, uint value, uint mask);
        /// <summary>Register value without read side effects (for XOR alias writes).</summary>
        protected virtual uint Peek(long offset) => Read(offset);

        protected static uint Merge(uint old, uint value, uint mask) => (old & ~mask) | (value & mask);

        /// <summary>Bits a write clears in a write-1-to-clear register: the written ones for a plain write, the
        /// named bits for an alias write (the SDK clears flags with hw_clear_bits as well as by writing 1s).</summary>
        protected static uint W1C(uint value, uint mask) => mask == 0xFFFFFFFF ? value : mask;

        protected readonly IMachine machine;
    }

    /// <summary>A block of plain read/write registers with reset values (SYSCFG, BUSCTRL, PADS, TBMAN, SYSINFO, VREG ...).</summary>
    public class RP2040_Registers : RP2040_Peripheral
    {
        public RP2040_Registers(IMachine machine, int count = 64, int resetBit = -1, uint resetValue = 0, string readOnly = "",
            string resetValues = "") : base(machine, resetBit)
        {
            regs = new uint[count];
            this.resetValue = resetValue;
            foreach(var p in resetValues.Split(new[] { ',', ' ' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var kv = p.Split('=');
                initial[Convert.ToInt32(kv[0], 16) / 4] = Convert.ToUInt32(kv[1], 16);
            }
            foreach(var p in readOnly.Split(new[] { ',', ' ' }, StringSplitOptions.RemoveEmptyEntries))
            {
                ro.Add(Convert.ToInt32(p, 16) / 4);
            }
            Reset();
        }

        public override void Reset()
        {
            for(var i = 0; i < regs.Length; i++)
            {
                regs[i] = initial.TryGetValue(i, out var v) ? v : resetValue;
            }
        }

        public uint this[int offset] { get => regs[offset / 4]; set => regs[offset / 4] = value; }

        protected override uint Read(long offset)
        {
            var i = (int)(offset / 4);
            return i < regs.Length ? regs[i] : 0;
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            var i = (int)(offset / 4);
            if(i < regs.Length && !ro.Contains(i))
            {
                regs[i] = Merge(regs[i], value, mask);
                Written?.Invoke((int)offset, regs[i]);
            }
        }

        public event Action<int, uint> Written;

        private readonly uint[] regs;
        private readonly uint resetValue;
        private readonly Dictionary<int, uint> initial = new Dictionary<int, uint>();
        private readonly HashSet<int> ro = new HashSet<int>();
    }

    /// <summary>
    /// RESETS (2.14): RESET (all blocks held at power-up, 0x01FFFFFF), WDSEL, RESET_DONE = ~RESET. Putting a block
    /// into reset resets its model (blocks are found through <see cref="RP2040_Peripheral.ResetBit"/>).
    /// </summary>
    public class RP2040_Resets : RP2040_Peripheral
    {
        public RP2040_Resets(IMachine machine, uint blocks = 0x01FFFFFF) : base(machine)
        {
            All = blocks;
            Reset();
        }

        public override void Reset()
        {
            reset = All;
            wdsel = 0;
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x0: return reset;
            case 0x4: return wdsel;
            case 0x8: return ~reset & All;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x0:
                var old = reset;
                reset = Merge(reset, value, mask) & All;
                var entered = reset & ~old;
                if(entered != 0)
                {
                    foreach(var p in machine.GetPeripheralsOfType<RP2040_Peripheral>())
                    {
                        if(p.ResetBit >= 0 && (entered & (1u << p.ResetBit)) != 0 && !(p is RP2040_Resets))
                        {
                            p.Reset();
                        }
                    }
                }
                break;
            case 0x4:
                wdsel = Merge(wdsel, value, mask) & All;
                break;
            }
        }

        public bool InReset(int bit) => (reset & (1u << bit)) != 0;

        private uint reset, wdsel;
        private readonly uint All;           // one bit per block: 25 on the RP2040, 29 on the RP2350
    }

    /// <summary>
    /// PSM (2.13): FRCE_ON, FRCE_OFF, WDSEL, DONE. FRCE_OFF.PROC1 (bit 16) holds core 1 in reset; releasing it
    /// restarts core 1 from the boot ROM (which then announces itself to core 0 through the SIO FIFO).
    /// </summary>
    public class RP2040_PSM : RP2040_Peripheral
    {
        public RP2040_PSM(IMachine machine, ICPU cpu1 = null) : base(machine)
        {
            this.cpu1 = cpu1;
            Reset();
        }

        public override void Reset()
        {
            frceOn = frceOff = wdsel = 0;
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x0: return frceOn;
            case 0x4: return frceOff;
            case 0x8: return wdsel;
            case 0xC: return All & ~frceOff;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x0:
                frceOn = Merge(frceOn, value, mask) & All;
                break;
            case 0x4:
                var old = frceOff;
                frceOff = Merge(frceOff, value, mask) & All;
                if(((old ^ frceOff) & Proc1) != 0 && cpu1 != null)
                {
                    var off = (frceOff & Proc1) != 0;
                    machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => SetCore1(off));
                }
                break;
            case 0x8:
                wdsel = Merge(wdsel, value, mask) & All;
                break;
            }
        }

        private void SetCore1(bool off)
        {
            if(off)
            {
                cpu1.IsHalted = true;
                return;
            }
            cpu1.Reset();
            cpu1.IsHalted = false;
            if(cpu1 is TranslationCPU t)
            {
                t.Resume();
            }
        }

        private uint frceOn, frceOff, wdsel;
        private readonly ICPU cpu1;
        private const uint All = 0x1FFFF;
        private const uint Proc1 = 1u << 16;
    }

    /// <summary>Crystal oscillator (2.16): CTRL (ENABLE 0xFAB / 0xD1E), STATUS (ENABLED, STABLE), DORMANT, STARTUP, COUNT.</summary>
    public class RP2040_XOSC : RP2040_Peripheral
    {
        public RP2040_XOSC(IMachine machine, long frequency = 12000000) : base(machine)
        {
            Frequency = frequency;
            Reset();
        }

        public long Frequency { get; }
        public bool Running => ((ctrl >> 12) & 0xFFF) == 0xFAB;

        public override void Reset()
        {
            ctrl = 0xAA0;
            startup = 0xC4;
            dormant = 0;
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return ctrl;
            case 0x04: return Running ? 0x80001000u : 0;
            case 0x08: return dormant;
            case 0x0C: return startup;
            case 0x1C: return 0;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x00: ctrl = Merge(ctrl, value, mask) & 0xFFFFFF; break;
            case 0x08: dormant = Merge(dormant, value, mask); break;
            case 0x0C: startup = Merge(startup, value, mask) & 0x103FFF; break;
            }
        }

        private uint ctrl, startup, dormant;
    }

    /// <summary>Ring oscillator (2.17): nominal 6.5 MHz; STATUS reads stable/enabled; RANDOMBIT gives random bits.</summary>
    public class RP2040_ROSC : RP2040_Peripheral
    {
        public RP2040_ROSC(IMachine machine) : base(machine)
        {
            Reset();
        }

        public long Frequency => 6500000;

        public override void Reset()
        {
            regs[0] = 0xAA0;
            regs[4] = 0x10;
            for(var i = 1; i < 4; i++)
            {
                regs[i] = 0;
            }
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x18: return 0x80001000;
            case 0x1C: return (uint)rng.Next(2);
            case 0x20: return 0;
            default: return offset < 0x18 ? regs[offset / 4] : 0;
            }
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            if(offset < 0x18)
            {
                regs[offset / 4] = Merge(regs[offset / 4], value, mask);
            }
        }

        private readonly uint[] regs = new uint[6];
        private readonly Random rng = new Random(2040);
    }

    /// <summary>PLL (2.18): CS (REFDIV, LOCK), PWR, FBDIV_INT, PRIM (POSTDIV1/2). Fout = Fref / REFDIV x FBDIV / (PD1 x PD2).</summary>
    public class RP2040_PLL : RP2040_Peripheral
    {
        public RP2040_PLL(IMachine machine, RP2040_XOSC xosc, int resetBit = -1) : base(machine, resetBit)
        {
            this.xosc = xosc;
            Reset();
        }

        public long Frequency
        {
            get
            {
                if((pwr & 0x29) != 0 || fbdiv == 0 || (cs & 0x3F) == 0)
                {
                    return 0;
                }
                var pd1 = (prim >> 16) & 7;
                var pd2 = (prim >> 12) & 7;
                if(pd1 == 0 || pd2 == 0)
                {
                    return 0;
                }
                return xosc.Frequency / (cs & 0x3F) * fbdiv / (pd1 * pd2);
            }
        }

        public event Action Changed;

        public override void Reset()
        {
            cs = 1;
            pwr = 0x2D;
            fbdiv = 0;
            prim = 0x77000;
            Changed?.Invoke();
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x0: return cs | ((pwr & 0x21) == 0 && fbdiv != 0 ? 0x80000000u : 0);
            case 0x4: return pwr;
            case 0x8: return fbdiv;
            case 0xC: return prim;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x0: cs = Merge(cs, value, mask) & 0x13F; break;
            case 0x4: pwr = Merge(pwr, value, mask) & 0x2D; break;
            case 0x8: fbdiv = Merge(fbdiv, value, mask) & 0xFFF; break;
            case 0xC: prim = Merge(prim, value, mask) & 0x77000; break;
            }
            Changed?.Invoke();
        }

        private uint cs, pwr, fbdiv, prim;
        private readonly RP2040_XOSC xosc;
    }

    /// <summary>
    /// CLOCKS (2.15): the ten clock generators (CTRL, DIV, SELECTED), the frequency counter FC0 and the resus
    /// registers. Frequencies follow the configured sources and dividers; clk_sys sets both cores' speed
    /// (PerformanceInMips), and the frequency counter measures any source at once.
    /// Generators: 0-3 gpout0-3, 4 ref, 5 sys, 6 peri, 7 usb, 8 adc, 9 rtc.
    /// </summary>
    public class RP2040_Clocks : RP2040_Peripheral
    {
        public RP2040_Clocks(IMachine machine, RP2040_XOSC xosc, RP2040_ROSC rosc, RP2040_PLL pllSys, RP2040_PLL pllUsb,
            ICPU cpu0 = null, ICPU cpu1 = null) : base(machine)
        {
            this.xosc = xosc;
            this.rosc = rosc;
            this.pllSys = pllSys;
            this.pllUsb = pllUsb;
            cpus = new[] { cpu0, cpu1 }.Where(c => c != null).ToArray();
            pllSys.Changed += Update;
            pllUsb.Changed += Update;
            Reset();
        }

        public long RefHz => Gen(4);
        public long SysHz => Gen(5);
        public long PeriHz => Gen(6);
        public long UsbHz => Gen(7);
        public long AdcHz => Gen(8);
        public long RtcHz => Gen(9);
        public long GpinHz { get; set; }
        /// <summary>Raised when any clock frequency may have changed.</summary>
        public event Action Changed;

        public override void Reset()
        {
            for(var i = 0; i < 10; i++)
            {
                ctrl[i] = 0;
                div[i] = 0x100;
            }
            fc = new uint[8];
            fc[3] = 0;
            fc[4] = 0x1FFFFFF;
            fc[5] = 1;
            fc[6] = 8;
            resusCtrl = 0xFF;
            intE = intF = 0;
            Update();
        }

        public long Gen(int g)
        {
            if(g < 0 || g > 9)
            {
                return 0;
            }
            if(g != 4 && g != 5 && (ctrl[g] & (1u << 11)) == 0)
            {
                return 0;
            }
            var src = Source(g);
            if(g == 6)
            {
                return src;                                     // clk_peri has no divider
            }
            // ref, usb, adc: 2-bit integer divisor (0 = 4); gpout, sys, rtc: 24.8 (integer 0 = 2^24)
            double d;
            if(g == 4 || g == 7 || g == 8)
            {
                var i = (div[g] >> 8) & 3;
                d = i == 0 ? 4 : i;
            }
            else
            {
                var i = div[g] >> 8;
                d = (i == 0 ? (1 << 24) : i) + (div[g] & 0xFF) / 256.0;
            }
            return (long)(src / d);
        }

        public long Fc(int src)
        {
            switch(src)
            {
            case 1: return pllSys.Frequency;
            case 2: return pllUsb.Frequency;
            case 3: case 4: return rosc.Frequency;
            case 5: return xosc.Running ? xosc.Frequency : 0;
            case 6: case 7: return GpinHz;
            case 8: return Gen(4);
            case 9: return Gen(5);
            case 10: return Gen(6);
            case 11: return Gen(7);
            case 12: return Gen(8);
            case 13: return Gen(9);
            default: return 0;
            }
        }

        protected override uint Read(long offset)
        {
            if(offset < 0x78)
            {
                var g = (int)(offset / 12);
                switch(offset % 12)
                {
                case 0: return ctrl[g];
                case 4: return g == 6 ? 1 : div[g];
                default:
                    if(g == 4)
                    {
                        return 1u << (int)(ctrl[g] & 3);
                    }
                    if(g == 5)
                    {
                        return 1u << (int)(ctrl[g] & 1);
                    }
                    return 1;
                }
            }
            switch(offset)
            {
            case 0x78: return resusCtrl;
            case 0x7C: return 0;
            case 0x80: case 0x84: case 0x88: case 0x8C: case 0x90: case 0x94:
                return fc[(offset - 0x80) / 4];
            case 0x98: return fcStatus;
            case 0x9C: return fcResult;
            case 0xA0: case 0xA4: case 0xA8: case 0xAC: return 0xFFFFFFFF;
            case 0xB0: return EnabledMask(0);
            case 0xB4: return EnabledMask(1);
            case 0xB8: return 0;
            case 0xBC: return intE;
            case 0xC0: return intF;
            case 0xC4: return intF & intE;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            if(offset < 0x78)
            {
                var g = (int)(offset / 12);
                switch(offset % 12)
                {
                case 0: ctrl[g] = Merge(ctrl[g], value, mask); break;
                case 4: if(g != 6) { div[g] = Merge(div[g], value, mask); } break;
                }
                Update();
                return;
            }
            switch(offset)
            {
            case 0x78: resusCtrl = Merge(resusCtrl, value, mask) & 0x110FF; break;
            case 0x80: case 0x84: case 0x88: case 0x8C: case 0x90:
                fc[(offset - 0x80) / 4] = Merge(fc[(offset - 0x80) / 4], value, mask);
                break;
            case 0x94:
                fc[5] = Merge(fc[5], value, mask) & 0xFF;
                var hz = Fc((int)fc[5]);
                var khz = hz / 1000.0;
                fcResult = (uint)Math.Round(khz * 32) & 0x3FFFFFFF;
                fcStatus = 0x11;                                // DONE, PASS (not RUNNING)
                break;
            case 0xBC: intE = Merge(intE, value, mask) & 1; break;
            case 0xC0: intF = Merge(intF, value, mask) & 1; break;
            }
        }

        private long Source(int g)
        {
            var aux = (ctrl[g] >> 5) & 0xF;
            switch(g)
            {
            case 4:                                             // ref: SRC 0 rosc, 1 aux, 2 xosc
                switch(ctrl[g] & 3)
                {
                case 0: return rosc.Frequency;
                case 2: return xosc.Running ? xosc.Frequency : 0;
                default: return (aux & 3) == 0 ? pllUsb.Frequency : GpinHz;
                }
            case 5:                                             // sys: SRC 0 clk_ref, 1 aux
                if((ctrl[g] & 1) == 0)
                {
                    return Gen(4);
                }
                switch(aux & 7)
                {
                case 0: return pllSys.Frequency;
                case 1: return pllUsb.Frequency;
                case 2: return rosc.Frequency;
                case 3: return xosc.Frequency;
                default: return GpinHz;
                }
            case 6:
                switch(aux & 7)
                {
                case 0: return Gen(5);
                case 1: return pllSys.Frequency;
                case 2: return pllUsb.Frequency;
                case 3: return rosc.Frequency;
                case 4: return xosc.Frequency;
                default: return GpinHz;
                }
            case 7: case 8: case 9:
                switch(aux & 7)
                {
                case 0: return pllUsb.Frequency;
                case 1: return pllSys.Frequency;
                case 2: return rosc.Frequency;
                case 3: return xosc.Frequency;
                default: return GpinHz;
                }
            default:                                            // gpout
                switch(aux)
                {
                case 0: return pllSys.Frequency;
                case 1: case 2: return GpinHz;
                case 3: return pllUsb.Frequency;
                case 4: return rosc.Frequency;
                case 5: return xosc.Frequency;
                case 6: return Gen(5);
                case 7: return Gen(7);
                case 8: return Gen(8);
                case 9: return Gen(9);
                case 10: return Gen(4);
                default: return 0;
                }
            }
        }

        private uint EnabledMask(int word)
        {
            return word == 0 ? 0xFFFFFFFF : 0x7FFF;
        }

        private void Update()
        {
            var sys = SysHz;
            if(sys > 0 && sys != lastSys)
            {
                lastSys = sys;
                foreach(var c in cpus)
                {
                    if(c is BaseCPU b)
                    {
                        b.PerformanceInMips = (uint)Math.Max(1, sys / 1000000);
                    }
                }
            }
            Changed?.Invoke();
        }

        private readonly uint[] ctrl = new uint[10];
        private readonly uint[] div = new uint[10];
        private uint[] fc = new uint[8];
        private uint fcStatus, fcResult, resusCtrl, intE, intF;
        private long lastSys;
        private readonly RP2040_XOSC xosc;
        private readonly RP2040_ROSC rosc;
        private readonly RP2040_PLL pllSys, pllUsb;
        private readonly ICPU[] cpus;
    }

    /// <summary>
    /// TIMER (4.6): 64-bit microsecond counter (TIMEHW/TIMELW write, TIMEHR/TIMELR latched read, TIMERAWH/L),
    /// four alarms on the low 32 bits (ARMED, write 1 to disarm), PAUSE, DBGPAUSE, INTR/INTE/INTF/INTS and
    /// the four alarm interrupt lines (outputs 0-3, to both cores).
    /// </summary>
    public class RP2040_Timer : RP2040_Peripheral, INumberedGPIOOutput
    {
        public RP2040_Timer(IMachine machine, int resetBit = 21, bool rp2350 = false) : base(machine, resetBit)
        {
            this.rp2350 = rp2350;
            counter = new LimitTimer(machine.ClockSource, 1000000, this, "us", limit: ulong.MaxValue, direction: Direction.Ascending,
                enabled: true, workMode: WorkMode.Periodic, eventEnabled: false);
            var d = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 4; i++)
            {
                var n = i;
                d[i] = new GPIO();
                alarms[i] = new LimitTimer(machine.ClockSource, 1000000, this, "alarm" + i, limit: 1, direction: Direction.Ascending,
                    workMode: WorkMode.OneShot, eventEnabled: true);
                alarms[i].LimitReached += () => Fire(n);
            }
            Connections = d;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public ulong Now => counter.Value;

        public override void Reset()
        {
            counter.Value = 0;
            counter.Enabled = true;
            armed = intr = inte = intf = 0;
            paused = false;
            dbgpause = 7;
            latchHigh = 0;
            lowWrite = 0;
            for(var i = 0; i < 4; i++)
            {
                alarm[i] = 0;
                alarms[i].Enabled = false;
            }
            Update();
        }

        /// <summary>The RP2350 has LOCKED and SOURCE at 0x34 and 0x38, with the interrupt registers after them.</summary>
        private long Layout(long offset)
        {
            if(!rp2350 || offset < 0x34)
            {
                return offset;
            }
            return offset < 0x3C ? -1 : offset - 8;
        }

        protected override uint Read(long offset)
        {
            switch(Layout(offset))
            {
            case 0x08: return latchHigh;
            case 0x0C:
                var now = Now;
                latchHigh = (uint)(now >> 32);
                return (uint)now;
            case 0x10: case 0x14: case 0x18: case 0x1C: return alarm[(offset - 0x10) / 4];
            case 0x20: return armed;
            case 0x24: return (uint)(Now >> 32);
            case 0x28: return (uint)Now;
            case 0x2C: return dbgpause;
            case 0x30: return paused ? 1u : 0;
            case 0x34: return intr;
            case 0x38: return inte;
            case 0x3C: return intf;
            case 0x40: return (intr | intf) & inte;
            default: return 0;
            }
        }

        protected override uint Peek(long offset) => offset == 0x0C ? (uint)Now : Read(offset);

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(Layout(offset))
            {
            case 0x00:
                counter.Value = (ulong)Merge(0, value, mask) << 32 | lowWrite;
                Rearm();
                break;
            case 0x04:
                lowWrite = Merge(0, value, mask);
                break;
            case 0x10: case 0x14: case 0x18: case 0x1C:
                var n = (int)(offset - 0x10) / 4;
                alarm[n] = Merge(alarm[n], value, mask);
                armed |= 1u << n;
                Arm(n);
                break;
            case 0x20:
                var dis = value & mask & 0xF;
                armed &= ~dis;
                for(var i = 0; i < 4; i++)
                {
                    if((dis & (1u << i)) != 0)
                    {
                        alarms[i].Enabled = false;
                    }
                }
                break;
            case 0x2C: dbgpause = Merge(dbgpause, value, mask) & 6; break;
            case 0x30:
                paused = (Merge(paused ? 1u : 0, value, mask) & 1) != 0;
                counter.Enabled = !paused;
                Rearm();
                break;
            case 0x34: intr &= ~W1C(value, mask); Update(); break;
            case 0x38: inte = Merge(inte, value, mask) & 0xF; Update(); break;
            case 0x3C: intf = Merge(intf, value, mask) & 0xF; Update(); break;
            }
        }

        private readonly bool rp2350;

        private void Arm(int n)
        {
            alarms[n].Enabled = false;
            if((armed & (1u << n)) == 0 || paused)
            {
                return;
            }
            var delta = (ulong)(uint)(alarm[n] - (uint)Now);
            if(delta == 0)
            {
                delta = 1UL << 32;
            }
            alarms[n].Value = 0;
            alarms[n].Limit = delta;
            alarms[n].Enabled = true;
        }

        private void Rearm()
        {
            for(var i = 0; i < 4; i++)
            {
                Arm(i);
            }
        }

        private void Fire(int n)
        {
            if((armed & (1u << n)) == 0)
            {
                return;
            }
            armed &= ~(1u << n);
            intr |= 1u << n;
            Update();
        }

        private void Update()
        {
            var s = (intr | intf) & inte;
            for(var i = 0; i < 4; i++)
            {
                Connections[i].Set((s & (1u << i)) != 0);
            }
        }

        private readonly LimitTimer counter;
        private readonly LimitTimer[] alarms = new LimitTimer[4];
        private readonly uint[] alarm = new uint[4];
        private uint armed, intr, inte, intf, dbgpause, latchHigh, lowWrite;
        private bool paused;
    }

    /// <summary>
    /// WATCHDOG (4.7): CTRL (TIME, ENABLE, TRIGGER, PAUSE_*), LOAD, REASON (TIMER, FORCE), SCRATCH0-7 and TICK.
    /// The counter runs at 1 MHz once TICK is enabled and decrements twice per tick (RP2040-E1, which the SDK
    /// compensates for). Expiry or TRIGGER reboots the chip: peripherals and cores restart, RAM and the scratch
    /// registers are kept, and REASON tells why (the boot ROM then honours a SCRATCH4 reboot-to-address request).
    /// </summary>
    public class RP2040_Watchdog : RP2040_Peripheral
    {
        public RP2040_Watchdog(IMachine machine) : base(machine)
        {
            timer = new LimitTimer(machine.ClockSource, 1000000, this, "wdt", limit: 0x1000000, direction: Direction.Descending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += () => Reboot(1);
            Reset();
        }

        public override void Reset()
        {
            timer.Enabled = false;
            ctrl = 0x07000000;
            load = 0;
            if(!keep)
            {
                reason = 0;
                Array.Clear(scratch, 0, scratch.Length);
            }
            keep = false;
            tick = 0x200;                                       // ENABLE, CYCLES 0 (the SDK sets 12)
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00:
                return (ctrl & ~0xFFFFFFu) | (timer.Enabled ? (uint)Math.Min(0xFFFFFF, timer.Value * 2) : count);
            case 0x08: return reason;
            case 0x2C: return tick | ((tick & 0x200) != 0 ? 0x400u : 0);
            default:
                if(offset >= 0x0C && offset <= 0x28)
                {
                    return scratch[(offset - 0x0C) / 4];
                }
                return 0;
            }
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x00:
                if((value & mask & 0x80000000) != 0)
                {
                    Reboot(2);
                    return;
                }
                var was = (ctrl & 0x40000000) != 0;
                ctrl = Merge(ctrl, value, mask) & 0x47000000;
                var en = (ctrl & 0x40000000) != 0;
                if(en && !was)
                {
                    Start();
                }
                else if(!en)
                {
                    count = timer.Enabled ? (uint)Math.Min(0xFFFFFF, timer.Value * 2) : count;
                    timer.Enabled = false;
                }
                break;
            case 0x04:
                count = Merge(0, value, mask) & 0xFFFFFF;
                if((ctrl & 0x40000000) != 0)
                {
                    Start();
                }
                break;
            case 0x2C:
                tick = Merge(tick, value, mask) & 0x3FF;
                break;
            default:
                if(offset >= 0x0C && offset <= 0x28)
                {
                    scratch[(offset - 0x0C) / 4] = Merge(scratch[(offset - 0x0C) / 4], value, mask);
                }
                break;
            }
        }

        private void Start()
        {
            timer.Enabled = false;
            var us = Math.Max(1UL, (count + 1) / 2);
            timer.Value = 0;
            timer.Limit = us;
            timer.Value = us;
            timer.Enabled = true;
        }

        private void Reboot(uint why)
        {
            timer.Enabled = false;
            this.Log(LogLevel.Info, "Watchdog reboot ({0})", why == 1 ? "timer" : "force");
            machine.LocalTimeSource.ExecuteInNearestSyncedState(_ =>
            {
                var savedReason = why;
                var savedScratch = (uint[])scratch.Clone();
                foreach(var p in machine.GetPeripheralsOfType<IPeripheral>().ToList())
                {
                    if(p is IMemory || p is ICPU || p is IBusController || p == this)
                    {
                        continue;
                    }
                    p.Reset();
                }
                keep = true;
                Reset();
                reason = savedReason;
                Array.Copy(savedScratch, scratch, scratch.Length);
                foreach(var c in machine.SystemBus.GetCPUs().OfType<TranslationCPU>())
                {
                    c.Reset();
                    c.IsHalted = false;
                    c.Resume();
                }
                // core 1 stays in its ROM wait loop until core 0 launches it again
            });
        }

        private readonly LimitTimer timer;
        private uint ctrl, load, reason, tick, count;
        private readonly uint[] scratch = new uint[8];
        private bool keep;
    }

    /// <summary>
    /// RTC (4.8): CLKDIV_M1 (1 Hz from clk_rtc), SETUP_0/1 (time to load), CTRL (RTC_ENABLE, RTC_ACTIVE, LOAD,
    /// FORCE_NOTLEAPYEAR), IRQ_SETUP_0/1 (match fields and enables, MATCH_ENA/MATCH_ACTIVE), RTC_1/RTC_0 (the
    /// running time: read RTC_0 first) and INTR/INTE/INTF/INTS. A second whose time matches the enabled fields raises
    /// the interrupt, which stays until the match is disabled (the SDK re-enables it for repeating alarms).
    /// </summary>
    public class RP2040_RTC : RP2040_Peripheral, IGPIOSender
    {
        public RP2040_RTC(IMachine machine, RP2040_Clocks clocks = null, int resetBit = 15) : base(machine, resetBit)
        {
            this.clocks = clocks;
            IRQ = new GPIO();
            sec = new LimitTimer(machine.ClockSource, 46875, this, "rtc", limit: 46875, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            sec.LimitReached += Tick;
            Reset();
        }

        public GPIO IRQ { get; }

        public override void Reset()
        {
            sec.Enabled = false;
            clkdiv = 0;
            setup0 = setup1 = ctrl = irq0 = irq1 = 0;
            inte = intf = 0;
            alarm = false;
            year = 0; month = 1; day = 1; dotw = 0; hour = minute = second = 0;
            Update();
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return clkdiv;
            case 0x04: return setup0;
            case 0x08: return setup1;
            case 0x0C: return ctrl | ((ctrl & 1) != 0 ? 2u : 0);
            case 0x10: return irq0 | ((irq0 & 0x10000000) != 0 ? 0x20000000u : 0);   // MATCH_ACTIVE follows MATCH_ENA
            case 0x14: return irq1;
            case 0x18: return (uint)(year << 12 | month << 8 | day);
            case 0x1C: return (uint)(dotw << 24 | hour << 16 | minute << 8 | second);
            case 0x20: return alarm ? 1u : 0;
            case 0x24: return inte;
            case 0x28: return intf;
            case 0x2C: return ((alarm ? 1u : 0) | intf) & inte;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x00:
                clkdiv = Merge(clkdiv, value, mask) & 0xFFFF;
                Retime();
                break;
            case 0x04: setup0 = Merge(setup0, value, mask) & 0xFFFF1F; break;
            case 0x08: setup1 = Merge(setup1, value, mask) & 0x71F3F3F; break;
            case 0x0C:
                var v = Merge(ctrl, value, mask);
                if((value & mask & 0x10) != 0)
                {
                    year = (int)(setup0 >> 12) & 0xFFF; month = (int)(setup0 >> 8) & 0xF; day = (int)setup0 & 0x1F;
                    dotw = (int)(setup1 >> 24) & 7; hour = (int)(setup1 >> 16) & 0x1F;
                    minute = (int)(setup1 >> 8) & 0x3F; second = (int)setup1 & 0x3F;
                }
                ctrl = v & 0x101;
                Retime();
                break;
            case 0x10:
                irq0 = Merge(irq0, value, mask) & 0x17FFFF1F;
                if((irq0 & 0x10000000) == 0)
                {
                    alarm = false;                              // disabling the match clears the interrupt
                }
                break;
            case 0x14: irq1 = Merge(irq1, value, mask) & 0xF71F3F3F; break;
            case 0x24: inte = Merge(inte, value, mask) & 1; break;
            case 0x28: intf = Merge(intf, value, mask) & 1; break;
            }
            Update();
        }

        private bool Matching
        {
            get
            {
                if((irq0 & 0x10000000) == 0 || (ctrl & 1) == 0)
                {
                    return false;
                }
                if((irq0 & 0x4000000) != 0 && year != ((irq0 >> 12) & 0xFFF)) { return false; }
                if((irq0 & 0x2000000) != 0 && month != ((irq0 >> 8) & 0xF)) { return false; }
                if((irq0 & 0x1000000) != 0 && day != (irq0 & 0x1F)) { return false; }
                if((irq1 & 0x80000000) != 0 && dotw != ((irq1 >> 24) & 7)) { return false; }
                if((irq1 & 0x40000000) != 0 && hour != ((irq1 >> 16) & 0x1F)) { return false; }
                if((irq1 & 0x20000000) != 0 && minute != ((irq1 >> 8) & 0x3F)) { return false; }
                if((irq1 & 0x10000000) != 0 && second != (irq1 & 0x3F)) { return false; }
                return true;
            }
        }

        private void Retime()
        {
            var running = (ctrl & 1) != 0;
            var hz = clocks?.RtcHz ?? 46875;
            if(hz <= 0)
            {
                hz = 46875;
            }
            sec.Enabled = false;
            if(running)
            {
                sec.Frequency = (ulong)hz;
                sec.Value = 0;
                sec.Limit = clkdiv + 1UL;
                sec.Enabled = true;
            }
        }

        private void Tick()
        {
            Advance();
            // the alarm is an event of the second that matches; it stays until the match is disabled
            if(Matching)
            {
                alarm = true;
            }
            Update();
        }

        private void Advance()
        {
            if(++second < 60)
            {
                return;
            }
            second = 0;
            if(++minute < 60)
            {
                return;
            }
            minute = 0;
            if(++hour < 24)
            {
                return;
            }
            hour = 0;
            dotw = (dotw + 1) % 7;
            var leap = (year % 4 == 0) && (ctrl & 0x100) == 0;
            var days = month == 2 ? (leap ? 29 : 28) : (month == 4 || month == 6 || month == 9 || month == 11) ? 30 : 31;
            if(++day > days)
            {
                day = 1;
                if(++month > 12)
                {
                    month = 1;
                    year++;
                }
            }
        }

        private void Update()
        {
            IRQ.Set((((alarm ? 1u : 0) | intf) & inte & 1) != 0);
        }

        private readonly LimitTimer sec;
        private readonly RP2040_Clocks clocks;
        private uint clkdiv, setup0, setup1, ctrl, irq0, irq1, inte, intf;
        private bool alarm;
        private int year, month, day, dotw, hour, minute, second;
    }

    /// <summary>
    /// XIP control (2.6.3) at 0x14000000: CTRL, FLUSH (STAT.FLUSH_READY), STAT, the cache counters (CTR_HIT,
    /// CTR_ACC: every streamed or SSI-free access counts as a hit here), and the streaming engine STREAM_ADDR /
    /// STREAM_CTR / STREAM_FIFO, which reads flash words for DMA (DREQ 37 while words remain).
    /// </summary>
    public class RP2040_XIPCtrl : RP2040_Peripheral, IRP2040DreqSource
    {
        public RP2040_XIPCtrl(IMachine machine, IMemory flash) : base(machine)
        {
            this.flash = flash;
            Reset();
        }

        public event Action DreqChanged;

        public override void Reset()
        {
            ctrl = 3;
            flushed = true;
            hit = acc = 0;
            streamAddr = 0;
            streamCtr = 0;
        }

        public bool IsDreqActive(int dreq) => dreq == 37 && streamCtr > 0;
        public void DreqAcknowledge(int dreq) { }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return ctrl;
            case 0x08: return (flushed ? 1u : 0) | (streamCtr == 0 ? 2u : 0) | (streamCtr > 0 ? 4u : 0);
            case 0x0C: return hit;
            case 0x10: return acc;
            case 0x14: return streamAddr;
            case 0x18: return streamCtr;
            case 0x1C:
                if(streamCtr == 0)
                {
                    return 0;
                }
                var w = machine.SystemBus.ReadDoubleWord(0x10000000UL + (streamAddr & 0xFFFFFC));
                streamAddr += 4;
                streamCtr--;
                hit++;
                acc++;
                if(streamCtr == 0)
                {
                    DreqChanged?.Invoke();
                }
                return w;
            default: return 0;
            }
        }

        protected override uint Peek(long offset) => offset == 0x1C ? 0 : Read(offset);

        protected override void Write(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x00: ctrl = Merge(ctrl, value, mask) & 0xB; break;
            case 0x04: flushed = true; break;
            case 0x0C: hit = 0; break;
            case 0x10: acc = 0; break;
            case 0x14: streamAddr = Merge(streamAddr, value, mask) & 0xFFFFFFC; break;
            case 0x18:
                streamCtr = Merge(streamCtr, value, mask) & 0x3FFFFF;
                DreqChanged?.Invoke();
                break;
            }
        }

        private uint ctrl, hit, acc, streamAddr, streamCtr;
        private bool flushed;
        private readonly IMemory flash;
    }

    /// <summary>
    /// SSI (2.6.4, DW_apb_ssi) at 0x18000000 with a W25Q-style SPI flash behind it. Supports the commands the
    /// boot stage 2, the ROM and the SDK send: 03h/0Bh read, 9Fh JEDEC ID (EF 40 15), 4Bh unique ID, 05h/35h/15h
    /// status (QE set), 01h/31h write status, 06h/04h write enable/disable, 02h page program, 20h/52h/D8h/C7h
    /// erase. A command ends when chip select rises: either the IO_QSPI SS override goes high or, with no
    /// override, the TX FIFO has drained and software reads SR. Transmit-and-receive mode returns one frame per
    /// frame sent; EEPROM-read mode returns CTRLR1.NDF + 1 frames after the command. XIP reads bypass the SSI
    /// (the flash memory is mapped directly). DMA: DREQ 38 (TX) and 39 (RX) through DMACR.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class RP2040_SSI : IDoubleWordPeripheral, IKnownSize, IRP2040DreqSource
    {
        public RP2040_SSI(IMachine machine, IMemory flash, string uniqueId = "E6614103E7452D2F")
        {
            this.machine = machine;
            this.flash = flash;
            for(var i = 0; i < 8; i++)
            {
                uid[i] = Convert.ToByte(uniqueId.Substring(2 * i, 2), 16);
            }
            Reset();
        }

        public long Size => 0x1000;
        public event Action DreqChanged;

        public void Reset()
        {
            ctrlr0 = 0x70000;
            ctrlr1 = 0;
            ssienr = 0;
            ser = 0;
            baudr = 0;
            dmacr = 0;
            spiCtrlr0 = 0x3000000;
            rx.Clear();
            cmd.Clear();
            csOverride = null;
            wel = false;
        }

        public bool IsDreqActive(int dreq) => (dreq == 38 && (dmacr & 2) != 0) || (dreq == 39 && (dmacr & 1) != 0 && rx.Count > 0);
        public void DreqAcknowledge(int dreq) { }

        /// <summary>Chip-select override from IO_QSPI: true = forced low (selected), false = forced high, null = normal.</summary>
        public void SetChipSelectOverride(bool? low)
        {
            var was = csOverride;
            csOverride = low;
            if(low != true && was == true)
            {
                EndCommand();
            }
            if(low == true && was != true)
            {
                EndCommand();
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return ctrlr0;
            case 0x04: return ctrlr1;
            case 0x08: return ssienr;
            case 0x10: return ser;
            case 0x14: return baudr;
            case 0x20: return 0;
            case 0x24: return (uint)rx.Count;
            case 0x28:
                if(csOverride == null)
                {
                    EndCommand();
                }
                return 0x6 | (rx.Count > 0 ? 0x8u : 0);    // TFNF, TFE, RFNE, not busy
            case 0x4C: return dmacr;
            case 0x58: return 0x51535049;
            case 0x5C: return 0x3430312A;
            case 0x60:
                if(rx.Count == 0)
                {
                    return 0;
                }
                var v = rx.Dequeue();
                if(rx.Count == 0)
                {
                    DreqChanged?.Invoke();
                }
                return v;
            case 0xF4: return spiCtrlr0;
            default: return regs.TryGetValue(offset, out var r) ? r : 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: ctrlr0 = value; break;
            case 0x04: ctrlr1 = value & 0xFFFF; break;
            case 0x08:
                ssienr = value & 1;
                if(ssienr == 0)
                {
                    rx.Clear();
                    EndCommand();
                }
                break;
            case 0x10: ser = value & 1; break;
            case 0x14: baudr = value; break;
            case 0x4C:
                dmacr = value & 3;
                DreqChanged?.Invoke();
                break;
            case 0x60:
                Frame(value);
                break;
            case 0xF4: spiCtrlr0 = value; break;
            default: regs[offset] = value; break;
            }
        }

        private int FrameBits => (int)((ctrlr0 >> 16) & 0x1F) + 1;
        private int Tmod => (int)((ctrlr0 >> 8) & 3);

        private void Frame(uint value)
        {
            var bytes = (FrameBits + 7) / 8;
            var data = new List<byte>();
            for(var i = bytes - 1; i >= 0; i--)
            {
                data.Add((byte)(value >> (8 * i)));
            }
            if(Tmod == 3 && ((ctrlr0 >> 21) & 3) != 0 && ((spiCtrlr0 >> 8) & 3) == 0)
            {
                // dual/quad EEPROM read without an instruction (the XIP set-up boot2 leaves, continuous read mode):
                // the frame is address << 8 | mode bits; NDF + 1 frames of flash data follow, first byte in the MSBs
                var addr = FrameBits >= 32 ? value >> 8 : value;
                var frames = (int)ctrlr1 + 1;
                for(var f = 0; f < frames; f++)
                {
                    uint w = 0;
                    for(var i = 0; i < bytes; i++)
                    {
                        w = w << 8 | machine.SystemBus.ReadByte(0x10000000UL + ((addr + (uint)(f * bytes + i)) & (FlashSize - 1)));
                    }
                    rx.Enqueue(w);
                }
                DreqChanged?.Invoke();
                return;
            }
            if(Tmod == 3)
            {
                foreach(var b in data)
                {
                    cmd.Add(b);
                }
                // EEPROM read: after the command and address, clock out NDF + 1 frames
                if(cmd.Count >= 4)
                {
                    var frames = (int)ctrlr1 + 1;
                    for(var f = 0; f < frames; f++)
                    {
                        uint w = 0;
                        for(var i = 0; i < bytes; i++)
                        {
                            w = w << 8 | Respond();
                        }
                        rx.Enqueue(w);
                    }
                    DreqChanged?.Invoke();
                }
                return;
            }
            uint r = 0;
            foreach(var b in data)
            {
                var o = Respond(b);
                r = r << 8 | o;
            }
            if(Tmod != 1)
            {
                rx.Enqueue(r);
                DreqChanged?.Invoke();
            }
        }

        private byte Respond(byte? mosi = null)
        {
            if(mosi.HasValue)
            {
                cmd.Add(mosi.Value);
            }
            else
            {
                cmd.Add(0);
            }
            var n = cmd.Count - 1;                              // index of this byte in the command
            if(n == 0)
            {
                return 0xFF;
            }
            var c = cmd[0];
            switch(c)
            {
            case 0x9F:
                return n <= 3 ? new byte[] { 0xEF, 0x40, 0x15 }[n - 1] : (byte)0;
            case 0x4B:
                return n >= 5 && n <= 12 ? uid[n - 5] : (byte)0;
            case 0x05:
                return (byte)(wel ? 2 : 0);
            case 0x35:
                return 0x02;
            case 0x15:
                return 0;
            case 0x03: case 0x0B:
            {
                var dummy = c == 0x0B ? 1 : 0;
                if(n < 4 + dummy)
                {
                    return 0;
                }
                var a = Address() + (uint)(n - 4 - dummy);
                return machine.SystemBus.ReadByte(0x10000000UL + (a & (FlashSize - 1)));
            }
            case 0x02:
                if(n >= 4 && wel)
                {
                    var a = Address() + (uint)(n - 4);
                    var page = Address() & ~0xFFu;
                    a = page | (a & 0xFF);
                    var p = 0x10000000UL + (a & (FlashSize - 1));
                    machine.SystemBus.WriteByte(p, (byte)(machine.SystemBus.ReadByte(p) & cmd[n]));
                }
                return 0;
            default:
                return 0;
            }
        }

        private uint Address() => cmd.Count >= 4 ? (uint)(cmd[1] << 16 | cmd[2] << 8 | cmd[3]) : 0;

        private void EndCommand()
        {
            if(cmd.Count > 0)
            {
                switch(cmd[0])
                {
                case 0x06: wel = true; break;
                case 0x04: wel = false; break;
                case 0x01: case 0x31: wel = false; break;
                case 0x02: wel = false; break;
                case 0x20: Erase(0x1000); break;
                case 0x52: Erase(0x8000); break;
                case 0xD8: Erase(0x10000); break;
                case 0xC7: case 0x60:
                    if(wel)
                    {
                        for(uint a = 0; a < FlashSize; a += 4)
                        {
                            machine.SystemBus.WriteDoubleWord(0x10000000UL + a, 0xFFFFFFFF);
                        }
                    }
                    wel = false;
                    break;
                }
            }
            cmd.Clear();
        }

        private void Erase(uint size)
        {
            if(wel && cmd.Count >= 4)
            {
                var a = Address() & ~(size - 1);
                for(uint i = 0; i < size; i += 4)
                {
                    machine.SystemBus.WriteDoubleWord(0x10000000UL + ((a + i) & (FlashSize - 1)), 0xFFFFFFFF);
                }
            }
            wel = false;
        }

        private uint FlashSize => (uint)(flash?.Size ?? 0x200000);

        private readonly IMachine machine;
        private readonly IMemory flash;
        private readonly byte[] uid = new byte[8];
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private readonly Queue<uint> rx = new Queue<uint>();
        private readonly List<byte> cmd = new List<byte>();
        private uint ctrlr0, ctrlr1, ssienr, ser, baudr, dmacr, spiCtrlr0;
        private bool? csOverride;
        private bool wel;
    }

    /// <summary>
    /// IO_QSPI (2.19.6): GPIO_QSPI_SCLK/SS/SD0-3 STATUS and CTRL plus the interrupt registers. The SS pin's
    /// OUTOVER (2 = drive low, 3 = drive high) is the chip select the SDK forces for direct flash commands.
    /// </summary>
    public class RP2040_IOQSPI : RP2040_Peripheral
    {
        public RP2040_IOQSPI(IMachine machine, RP2040_SSI ssi = null, int resetBit = 6) : base(machine, resetBit)
        {
            this.ssi = ssi;
            Reset();
        }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            ssi?.SetChipSelectOverride(null);
        }

        protected override uint Read(long offset)
        {
            if(offset < 0x30 && (offset & 4) == 0)
            {
                var ctl = regs[offset / 4 + 1];
                var over = (ctl >> 8) & 3;
                var level = over == 3 || (over == 0 && offset == 0x08);
                return level ? 0x00020000u | 0x00000200u : 0;
            }
            return offset < 0x60 ? regs[offset / 4] : 0;
        }

        protected override void Write(long offset, uint value, uint mask)
        {
            if(offset >= 0x60)
            {
                return;
            }
            regs[offset / 4] = Merge(regs[offset / 4], value, mask);
            if(offset == 0x0C)
            {
                var over = (regs[3] >> 8) & 3;
                ssi?.SetChipSelectOverride(over == 2 ? true : over == 3 ? (bool?)false : null);
            }
        }

        private readonly uint[] regs = new uint[24];
        private readonly RP2040_SSI ssi;
    }

    /// <summary>
    /// XIP_AUX (2.6.3.4) at 0x50400000: DMA-friendly views of the streaming FIFO (+0x0) and the SSI data register
    /// (TX at +0x4, RX at +0x8).
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class RP2040_XIPAux : IDoubleWordPeripheral, IKnownSize
    {
        public RP2040_XIPAux(IMachine machine, RP2040_XIPCtrl xip, RP2040_SSI ssi = null)
        {
            this.xip = xip;
            this.ssi = ssi;
        }

        public long Size => 0x1000;

        public void Reset()
        {
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x0: return xip.ReadDoubleWord(0x1C);
            case 0x8: return ssi?.ReadDoubleWord(0x60) ?? 0;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x4)
            {
                ssi?.WriteDoubleWord(0x60, value);
            }
        }

        private readonly RP2040_XIPCtrl xip;
        private readonly RP2040_SSI ssi;
    }

    /// <summary>Source of DMA requests (2.5.3.1): a peripheral asks for transfers on its DREQ numbers.</summary>
    public interface IRP2040DreqSource
    {
        /// <summary>True while the peripheral can take (TX) or give (RX) another item.</summary>
        bool IsDreqActive(int dreq);
        /// <summary>Called after each DMA transfer paced by the DREQ (for pulse-type requests such as PWM wrap).</summary>
        void DreqAcknowledge(int dreq);
        /// <summary>Raised when a DREQ may have become active.</summary>
        event Action DreqChanged;
    }
}
