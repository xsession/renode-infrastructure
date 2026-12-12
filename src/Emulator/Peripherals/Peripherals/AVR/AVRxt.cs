//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// megaAVR 0-series / tinyAVR 0/1/2-series I/O port PORTx (DS40002015): DIR (+0), DIRSET, DIRCLR, DIRTGL,
    /// OUT (+4), OUTSET, OUTCLR, OUTTGL, IN (+8), INTFLAGS (+9), PORTCTRL (+0x0A), PIN0CTRL-PIN7CTRL (+0x10..0x17:
    /// ISC sense, PULLUPEN, INVEN). Pin GPIOs as <see cref="AVR_Port"/> (0-7 driven high, 8-15 the bus view;
    /// inputs drive the pins). A pin change of the configured sense sets INTFLAGS; <see cref="IRQ"/> is the port
    /// vector (pending while any flag of a pin with interrupts enabled is set). The VPORT block reaches the same
    /// port through <see cref="AVRxt_VirtualPort"/>.
    /// </summary>
    public class AVRxt_Port : AVR_Port
    {
        public AVRxt_Port(IMachine machine, int width = 8) : base(machine, width)
        {
            IRQ = new GPIO();
            PinChanged += OnPinChanged;
        }

        public GPIO IRQ { get; }

        public override long Size => 0x18;

        public byte Flags => flags;

        public override void Reset()
        {
            base.Reset();
            if(pinctrl == null)
            {
                pinctrl = new byte[8];
            }
            Array.Clear(pinctrl, 0, 8);
            flags = 0;
            portctrl = 0;
            IRQ?.Unset();
        }

        public override byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0x0: case 0x1: case 0x2: case 0x3: return ddr;
            case 0x4: case 0x5: case 0x6: case 0x7: return port;
            case 0x8: return Input();
            case 0x9: return flags;
            case 0xA: return portctrl;
            default:
                if(offset >= 0x10 && offset < 0x18)
                {
                    return pinctrl[offset - 0x10];
                }
                return 0;
            }
        }

        public override void WriteByte(long offset, byte value)
        {
            value = Mask(value);
            switch(offset)
            {
            case 0x0: ddr = value; break;
            case 0x1: ddr |= value; break;
            case 0x2: ddr &= (byte)~value; break;
            case 0x3: ddr ^= value; break;
            case 0x4: port = value; break;
            case 0x5: port |= value; break;
            case 0x6: port &= (byte)~value; break;
            case 0x7: port ^= value; break;
            case 0x8: port ^= value; break;     // writing IN toggles OUT
            case 0x9: flags &= (byte)~value; UpdateIrq(); return;
            case 0xA: portctrl = value; return;
            default:
                if(offset >= 0x10 && offset < 0x18)
                {
                    pinctrl[offset - 0x10] = value;
                    UpdateIrq();
                }
                break;
            }
            Update();
        }

        /// <summary>The IN register: pin levels, inverted where PINnCTRL.INVEN is set.</summary>
        public byte Input()
        {
            var v = Levels();
            for(var i = 0; i < 8; i++)
            {
                if((pinctrl[i] & 0x80) != 0)
                {
                    v ^= (byte)(1 << i);
                }
            }
            return v;
        }

        protected override bool PullUp(int i) => pinctrl != null && (ddr & (1 << i)) == 0 && (pinctrl[i] & 0x08) != 0;

        private void OnPinChanged(int pin, bool level)
        {
            if(pinctrl == null)
            {
                return;
            }
            var c = pinctrl[pin];
            if((c & 0x80) != 0)
            {
                level = !level;
            }
            switch(c & 7)
            {
            case 1: flags |= (byte)(1 << pin); break;               // both edges
            case 2: if(level) { flags |= (byte)(1 << pin); } break; // rising
            case 3: if(!level) { flags |= (byte)(1 << pin); } break;// falling
            default: break;
            }
            UpdateIrq();
        }

        private void UpdateIrq()
        {
            var pending = false;
            var levels = Input();
            for(var i = 0; i < 8; i++)
            {
                var isc = pinctrl[i] & 7;
                if(isc >= 1 && isc <= 3 && (flags & (1 << i)) != 0)
                {
                    pending = true;
                }
                if(isc == 5 && (levels & (1 << i)) == 0)
                {
                    flags |= (byte)(1 << i);    // low level
                    pending = true;
                }
            }
            IRQ.Set(pending);
        }

        private byte[] pinctrl;
        private byte flags, portctrl;
    }

    /// <summary>VPORTx: DIR (+0), OUT (+1), IN (+2), INTFLAGS (+3) of an <see cref="AVRxt_Port"/> in the bit-accessible I/O space.</summary>
    public class AVRxt_VirtualPort : IBytePeripheral, IKnownSize
    {
        public AVRxt_VirtualPort(AVRxt_Port port)
        {
            this.port = port;
        }

        public long Size => 4;

        public void Reset()
        {
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0: return port.ReadByte(0);
            case 1: return port.ReadByte(4);
            case 2: return port.ReadByte(8);
            default: return port.ReadByte(9);
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0: port.WriteByte(0, value); break;
            case 1: port.WriteByte(4, value); break;
            case 2: port.WriteByte(7, value); break;    // writing VPORT.IN toggles OUT
            default: port.WriteByte(9, value); break;
            }
        }

        private readonly AVRxt_Port port;
    }

    /// <summary>
    /// Small megaAVR 0-series system blocks: CPUINT (STATUS shows LVL0EX from the CPU), CLKCTRL (MCLKSTATUS
    /// reports the oscillators stable), RSTCTRL (RSTFR reset flags, SWRR software reset), SLPCTRL, CPU CCP and
    /// the other registers as plain storage. Registered over one range each with <paramref name="kind"/>
    /// "cpuint", "clkctrl", "rstctrl" or "storage".
    /// </summary>
    public class AVRxt_SystemBlock : IBytePeripheral, IKnownSize
    {
        public AVRxt_SystemBlock(IMachine machine, string kind = "storage", long size = 0x10, CPU.AVR cpu = null)
        {
            this.machine = machine;
            this.kind = kind;
            this.size = size;
            this.cpu = cpu;
            regs = new byte[size];
            Reset();
        }

        public long Size => size;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            if(kind == "rstctrl")
            {
                regs[0] = resetFlags == 0 ? (byte)0x01 : resetFlags;   // PORF after power-on
                resetFlags = 0x10;  // SWRF unless changed: the next reset is a software one
            }
        }

        public byte ReadByte(long offset)
        {
            switch(kind)
            {
            case "cpuint":
                if(offset == 1)
                {
                    return (byte)(cpu != null && cpu.Level0Executing ? 0x01 : 0x00);
                }
                break;
            case "clkctrl":
                if(offset == 3)
                {
                    return 0x10;    // MCLKSTATUS: OSC20MS stable, no clock switch in progress
                }
                break;
            default:
                break;
            }
            return offset < size ? regs[offset] : (byte)0;
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset >= size)
            {
                return;
            }
            if(kind == "rstctrl")
            {
                if(offset == 0)
                {
                    regs[0] &= (byte)~value;    // flags clear by writing 1
                    return;
                }
                if(offset == 1 && (value & 1) != 0)
                {
                    this.Log(LogLevel.Info, "software reset");
                    resetFlags = 0x10;
                    machine.RequestReset();
                    return;
                }
            }
            regs[offset] = value;
        }

        /// <summary>RSTCTRL: the flags RSTFR shows after the next reset (e.g. 0x08 WDRF before a watchdog reset).</summary>
        public void SetNextResetFlags(byte flags)
        {
            resetFlags = flags;
        }

        private readonly IMachine machine;
        private readonly string kind;
        private readonly long size;
        private readonly CPU.AVR cpu;
        private readonly byte[] regs;
        private byte resetFlags;
    }

    /// <summary>
    /// megaAVR 0-series watchdog (WDT): CTRLA (+0: PERIOD bits 3:0 = 8 ... 8K cycles of the 1.024 kHz CLK_WDT, WINDOW
    /// bits 7:4), STATUS (+1: SYNCBUSY always 0, LOCK bit 7). WDR restarts the period; at its end the chip resets
    /// with RSTCTRL.RSTFR.WDRF. Not modelled: the window mode's early-WDR reset, the CCP protection of CTRLA.
    /// </summary>
    public class AVRxt_WDT : IBytePeripheral, IKnownSize
    {
        public AVRxt_WDT(IMachine machine, CPU.AVR cpu, AVRxt_SystemBlock rstctrl)
        {
            this.machine = machine;
            this.rstctrl = rstctrl;
            clock = new AVR_CycleClock(machine, this, 1024, "wdt");
            cpu.WatchdogReset += Restart;
            Reset();
        }

        public long Size => 0x10;

        public void Reset()
        {
            clock.Cancel();
            ctrla = 0;
            status = 0;
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0: return ctrla;
            case 1: return status;
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0:
                if((status & 0x80) != 0)
                {
                    return;     // locked
                }
                ctrla = value;
                Restart();
                break;
            case 1:
                status |= (byte)(value & 0x80);   // LOCK can only be set
                break;
            }
        }

        private void Restart()
        {
            var period = ctrla & 0x0F;
            if(period == 0 || period > 0x0B)
            {
                clock.Cancel();
                return;
            }
            clock.Schedule(4UL << period, () =>
            {
                this.Log(LogLevel.Info, "watchdog time-out: reset");
                rstctrl.SetNextResetFlags(0x08);
                machine.RequestReset();
            });
        }

        private readonly IMachine machine;
        private readonly AVRxt_SystemBlock rstctrl;
        private readonly AVR_CycleClock clock;
        private byte ctrla, status;
    }

    /// <summary>
    /// megaAVR 0-series TCA (16-bit Timer/Counter type A) in normal (single) mode: CTRLA (+0: CLKSEL /1../1024,
    /// ENABLE), CTRLB (+1: CMPnEN, WGMODE normal, frequency, single-slope, dual-slope), CTRLC/CTRLD (+2, +3: SPLITM),
    /// CTRLECLR/SET (+4, +5: RESTART, UPDATE, DIR), INTCTRL (+0x0A), INTFLAGS (+0x0B), TEMP (+0x0F), CNT (+0x20),
    /// PER (+0x26), CMP0-2 (+0x28..+0x2D) and their buffers PERBUF/CMPnBUF (+0x36..+0x3D, loaded at the update
    /// condition). Split mode (two 8-bit timers, LCNT/HCNT, LPER/HPER, LCMPn/HCMPn) counts down as the datasheet
    /// describes. Outputs WO0-WO5 drive the pins given in <paramref name="outputs"/> ("portb.0 portb.1 ...").
    /// <see cref="Prescale"/> is also the CLKTCA clock of the TCBs. GPIO outputs: 0 OVF/LUNF, 1 HUNF, 2-4 CMP0-2.
    /// </summary>
    public class AVRxt_TCA : IBytePeripheral, IKnownSize, INumberedGPIOOutput
    {
        public AVRxt_TCA(IMachine machine, long frequency = 16000000, string outputs = "")
        {
            this.machine = machine;
            outputNames = (outputs ?? "").Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries);
            clock = new AVR_CycleClock(machine, this, frequency, "tca");
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 5; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public long Size => 0x40;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public ulong Prescale => (regs[0] & 1) == 0 ? 0 : new ulong[] { 1, 2, 4, 8, 16, 64, 256, 1024 }[(regs[0] >> 1) & 7];

        public AVR_CycleClock Clock => clock;

        public void Reset()
        {
            clock.Reset();
            Array.Clear(regs, 0, regs.Length);
            per = 0xFFFF;
            perBuf = 0xFFFF;
            count = 0;
            down = false;
            Array.Clear(cmp, 0, 3);
            Array.Clear(cmpBuf, 0, 3);
            Array.Clear(level, 0, level.Length);
            intflags = 0;
            temp = 0;
            baseCycle = clock.Now;
            UpdateOutputs();
            UpdateIrq();
        }

        public byte ReadByte(long offset)
        {
            Resolve();
            Advance();
            if(Split)
            {
                switch(offset)
                {
                case 0x20: return (byte)lcnt;
                case 0x21: return (byte)hcnt;
                case 0x26: return (byte)lper;
                case 0x27: return (byte)hper;
                case 0x0B: return intflags;
                default:
                    if(offset >= 0x28 && offset <= 0x2D)
                    {
                        return (byte)(((offset - 0x28) & 1) == 0 ? lcmp[(offset - 0x28) / 2] : hcmp[(offset - 0x28) / 2]);
                    }
                    return offset < 0x20 ? regs[offset] : (byte)0;
                }
            }
            switch(offset)
            {
            case 0x0B: return intflags;
            case 0x0F: return temp;
            case 0x20: temp = (byte)(count >> 8); return (byte)count;
            case 0x26: temp = (byte)(per >> 8); return (byte)per;
            case 0x36: temp = (byte)(perBuf >> 8); return (byte)perBuf;
            default:
                if(offset >= 0x28 && offset <= 0x2D && (offset & 1) == 0)
                {
                    var v = cmp[(offset - 0x28) / 2];
                    temp = (byte)(v >> 8);
                    return (byte)v;
                }
                if(offset >= 0x38 && offset <= 0x3D && (offset & 1) == 0)
                {
                    var v = cmpBuf[(offset - 0x38) / 2];
                    temp = (byte)(v >> 8);
                    return (byte)v;
                }
                if((offset >= 0x21 && offset <= 0x3D) && (offset & 1) == 1)
                {
                    return temp;
                }
                return offset < 0x20 ? regs[offset] : (byte)0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            Resolve();
            Advance();
            if(Split)
            {
                WriteSplit(offset, value);
                Reconfigure();
                return;
            }
            switch(offset)
            {
            case 0x04: regs[0x04] &= (byte)~value; Command(value, false); break;
            case 0x05: regs[0x04] |= (byte)(value & 1); Command(value, true); break;
            case 0x06: regs[0x06] &= (byte)~value; break;
            case 0x07: regs[0x06] |= value; break;
            case 0x0B: intflags &= (byte)~value; break;
            case 0x0F: temp = value; break;
            case 0x20: case 0x26: case 0x28: case 0x2A: case 0x2C: case 0x36: case 0x38: case 0x3A: case 0x3C:
                lowByte = value;
                break;
            case 0x21: count = (ushort)(value << 8 | lowByte); baseCycle = clock.Now; break;
            case 0x27: per = (ushort)(value << 8 | lowByte); break;
            case 0x29: cmp[0] = (ushort)(value << 8 | lowByte); break;
            case 0x2B: cmp[1] = (ushort)(value << 8 | lowByte); break;
            case 0x2D: cmp[2] = (ushort)(value << 8 | lowByte); break;
            case 0x37: perBuf = (ushort)(value << 8 | lowByte); regs[0x06] |= 1; break;
            case 0x39: cmpBuf[0] = (ushort)(value << 8 | lowByte); regs[0x06] |= 2; break;
            case 0x3B: cmpBuf[1] = (ushort)(value << 8 | lowByte); regs[0x06] |= 4; break;
            case 0x3D: cmpBuf[2] = (ushort)(value << 8 | lowByte); regs[0x06] |= 8; break;
            default:
                if(offset < 0x20)
                {
                    regs[offset] = value;
                }
                break;
            }
            if(Prescale == 0)
            {
                LoadBuffers();
            }
            Reconfigure();
        }

        // ---- single mode ----

        private bool Split => (regs[3] & 1) != 0;
        private int Wgmode => regs[1] & 7;
        private bool Dual => Wgmode >= 5;

        private void Command(byte value, bool set)
        {
            var cmdBits = (value >> 2) & 3;
            if(!set || cmdBits == 0)
            {
                return;
            }
            if(cmdBits == 1)
            {
                LoadBuffers();  // UPDATE
            }
            else if(cmdBits == 2)
            {
                count = 0;      // RESTART
                down = false;
                baseCycle = clock.Now;
            }
        }

        private void LoadBuffers()
        {
            var valid = regs[0x06];
            if((valid & 1) != 0)
            {
                per = perBuf;
            }
            for(var i = 0; i < 3; i++)
            {
                if((valid & (2 << i)) != 0)
                {
                    cmp[i] = cmpBuf[i];
                }
            }
            regs[0x06] &= 0xF0;
        }

        private void Advance()
        {
            var now = clock.Now;
            var p = Prescale;
            if(p == 0)
            {
                baseCycle = now;
                return;
            }
            var ticks = now / p - baseCycle / p;
            baseCycle = now;
            if(ticks == 0)
            {
                return;
            }
            if(Split)
            {
                StepSplit(ticks);
                return;
            }
            var top = (ulong)Math.Max(1, (int)per);
            var period = Dual ? 2 * top : top + 1;
            if(ticks > 4 * period && !AnyOutput())
            {
                ticks -= (ticks - 2 * period) / period * period;
            }
            while(ticks > 0)
            {
                var d = NextDistance();
                if(ticks < d)
                {
                    count = (ushort)(down ? count - (int)ticks : count + (int)ticks);
                    return;
                }
                ticks -= d;
                Arrive(d);
            }
        }

        private ulong NextDistance()
        {
            var top = Math.Max(1, (int)per);
            ulong d = Dual
                ? (down ? (ulong)count : (count >= top ? 1UL : (ulong)(top - count)))
                : (count >= top ? 1UL : (ulong)(top - count + 1));
            for(var i = 0; i < 3; i++)
            {
                var v = cmp[i];
                if(!down && v > count && v <= top)
                {
                    d = Math.Min(d, (ulong)(v - count));
                }
                else if(down && v < count)
                {
                    d = Math.Min(d, (ulong)(count - v));
                }
            }
            return Math.Max(1UL, d);
        }

        private void Arrive(ulong d)
        {
            var top = Math.Max(1, (int)per);
            if(Dual)
            {
                count = (ushort)(down ? count - (int)d : count + (int)d);
                if(!down && count >= top)
                {
                    count = (ushort)top;
                    Match(count);
                    down = true;
                    if(Wgmode != 7)
                    {
                        intflags |= 1;
                    }
                    return;
                }
                if(down && count == 0)
                {
                    Match(0);
                    down = false;
                    intflags |= 1;
                    LoadBuffers();
                    return;
                }
                Match(count);
                return;
            }
            var next = count + (int)d;
            if(next > top)
            {
                count = 0;
                intflags |= 1;      // OVF
                LoadBuffers();
                if(Wgmode == 3)
                {
                    // single-slope PWM: outputs set at BOTTOM
                    for(var i = 0; i < 3; i++)
                    {
                        level[i] = cmp[i] != 0;
                    }
                    UpdateOutputs();
                }
                Match(0);
                return;
            }
            count = (ushort)next;
            Match(count);
        }

        private void Match(int v)
        {
            var changed = false;
            for(var i = 0; i < 3; i++)
            {
                if(cmp[i] != v)
                {
                    continue;
                }
                intflags |= (byte)(0x10 << i);
                var before = level[i];
                switch(Wgmode)
                {
                case 1: level[i] = !level[i]; break;            // frequency mode: toggle
                case 3: level[i] = false; break;                // single-slope: clear on match
                case 5: case 6: case 7: level[i] = down; break; // dual-slope: clear up, set down
                default: break;
                }
                changed |= before != level[i];
            }
            if(changed)
            {
                UpdateOutputs();
            }
        }

        // ---- split mode: two 8-bit down-counters ----

        private void WriteSplit(long offset, byte value)
        {
            switch(offset)
            {
            case 0x04: regs[0x04] &= (byte)~value; break;
            case 0x05:
                if(((value >> 2) & 3) == 2)
                {
                    lcnt = hcnt = 0;
                }
                break;
            case 0x0B: intflags &= (byte)~value; break;
            case 0x20: lcnt = value; break;
            case 0x21: hcnt = value; break;
            case 0x26: lper = value; break;
            case 0x27: hper = value; break;
            default:
                if(offset >= 0x28 && offset <= 0x2D)
                {
                    if(((offset - 0x28) & 1) == 0)
                    {
                        lcmp[(offset - 0x28) / 2] = value;
                    }
                    else
                    {
                        hcmp[(offset - 0x28) / 2] = value;
                    }
                }
                else if(offset < 0x20)
                {
                    regs[offset] = value;
                }
                break;
            }
        }

        private void StepSplit(ulong ticks)
        {
            // each 8-bit counter counts down from PER to 0; WOn is high while CNT < CMP (non-inverted PWM)
            ulong lp = (ulong)lper + 1, hp = (ulong)hper + 1;
            var lUnder = (ulong)lcnt < ticks % lp || ticks >= lp;
            var hUnder = (ulong)hcnt < ticks % hp || ticks >= hp;
            lcnt = (int)(((ulong)lcnt + lp - ticks % lp) % lp);
            hcnt = (int)(((ulong)hcnt + hp - ticks % hp) % hp);
            if(lUnder)
            {
                intflags |= 1;
            }
            if(hUnder)
            {
                intflags |= 2;
            }
        }

        private bool AnyOutput()
        {
            for(var i = 0; i < 3; i++)
            {
                if((regs[1] & (0x10 << i)) != 0 && outputs.Count > i && outputs[i].Item1 != null)
                {
                    return true;
                }
            }
            return false;
        }

        private void UpdateOutputs()
        {
            for(var i = 0; i < outputs.Count && i < 6; i++)
            {
                var (port, pin) = outputs[i];
                if(port == null)
                {
                    continue;
                }
                if(Split)
                {
                    var en = (regs[1] & (1 << i)) != 0;
                    var duty = i < 3 ? (lcmp[i] > 0 ? (double)lcmp[i] / (lper + 1) : 0) : (hcmp[i - 3] > 0 ? (double)hcmp[i - 3] / (hper + 1) : 0);
                    port.SetOverride(pin, en, duty >= 0.5, this);
                }
                else if(i < 3)
                {
                    port.SetOverride(pin, (regs[1] & (0x10 << i)) != 0 && (regs[0] & 1) != 0, level[i], this);
                }
            }
        }

        private void UpdateIrq()
        {
            var en = regs[0x0A];
            Connections[0].Set((intflags & en & 0x01) != 0);
            Connections[1].Set((intflags & en & 0x02) != 0);
            for(var i = 0; i < 3; i++)
            {
                Connections[2 + i].Set((intflags & en & (0x10 << i)) != 0);
            }
        }

        private void Reconfigure()
        {
            if(!Dual)
            {
                down = false;
            }
            UpdateOutputs();
            UpdateIrq();
            var p = Prescale;
            if(p == 0 || Split || ((regs[0x0A] & ~intflags & 0x73) == 0 && !AnyOutput()))
            {
                clock.Cancel();
                return;
            }
            var target = (baseCycle / p + NextDistance()) * p;
            clock.ScheduleAt(target, () =>
            {
                Advance();
                UpdateIrq();
                Reconfigure();
            });
        }

        private void Resolve()
        {
            if(resolved)
            {
                return;
            }
            resolved = true;
            foreach(var name in outputNames)
            {
                var dot = name.LastIndexOf('.');
                AVRxt_Port port = null;
                if(dot > 0)
                {
                    machine.TryGetByName("sysbus." + name.Substring(0, dot), out port);
                }
                outputs.Add((port, dot > 0 ? int.Parse(name.Substring(dot + 1)) : 0));
            }
        }

        private readonly IMachine machine;
        private readonly string[] outputNames;
        private readonly AVR_CycleClock clock;
        private readonly byte[] regs = new byte[0x40];
        private readonly ushort[] cmp = new ushort[3];
        private readonly ushort[] cmpBuf = new ushort[3];
        private readonly int[] lcmp = new int[3];
        private readonly int[] hcmp = new int[3];
        private readonly bool[] level = new bool[6];
        private readonly List<(AVRxt_Port, int)> outputs = new List<(AVRxt_Port, int)>();
        private ushort count, per, perBuf;
        private int lcnt, hcnt, lper = 0xFF, hper = 0xFF;
        private byte intflags, temp, lowByte;
        private bool down, resolved;
        private ulong baseCycle;
    }

    /// <summary>
    /// megaAVR 0-series TCB (16-bit Timer/Counter type B): CTRLA (+0: ENABLE, CLKSEL DIV1/DIV2/CLKTCA), CTRLB
    /// (+1: CNTMODE, CCMPEN), INTCTRL (+5), INTFLAGS (+6: CAPT), STATUS (+7: RUN), TEMP (+9), CNT (+0x0A), CCMP
    /// (+0x0C). Periodic interrupt mode: CNT counts up to CCMP, wraps to 0 and sets CAPT (Arduino's millis()
    /// timer). 8-bit PWM mode: CCMPL is the period and CCMPH the duty; WO drives <paramref name="output"/> when
    /// CCMPEN is set. Other modes (capture, frequency/pulse-width measurement, timeout) count without capturing.
    /// GPIO output: CAPT interrupt.
    /// </summary>
    public class AVRxt_TCB : IBytePeripheral, IKnownSize
    {
        public AVRxt_TCB(IMachine machine, AVRxt_TCA tca, long frequency = 16000000, string output = null)
        {
            this.machine = machine;
            this.tca = tca;
            outputName = output;
            clock = new AVR_CycleClock(machine, this, frequency, "tcb");
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 0x10;

        public GPIO IRQ { get; }

        public void Reset()
        {
            clock.Reset();
            ctrla = ctrlb = intctrl = intflags = temp = 0;
            cnt = 0;
            ccmp = 0;
            baseCycle = clock.Now;
            outLevel = false;
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            Resolve();
            Advance();
            switch(offset)
            {
            case 0x0: return ctrla;
            case 0x1: return ctrlb;
            case 0x5: return intctrl;
            case 0x6: return intflags;
            case 0x7: return (byte)((ctrla & 1) != 0 ? 1 : 0);
            case 0x9: return temp;
            case 0xA: temp = (byte)(cnt >> 8); return (byte)cnt;
            case 0xB: return temp;
            case 0xC: temp = (byte)(ccmp >> 8); return (byte)ccmp;
            case 0xD: return temp;
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            Resolve();
            Advance();
            switch(offset)
            {
            case 0x0: ctrla = value; break;
            case 0x1: ctrlb = value; break;
            case 0x5: intctrl = value; break;
            case 0x6: intflags &= (byte)~value; break;
            case 0x9: temp = value; break;
            case 0xA: temp = value; break;
            case 0xB: cnt = (ushort)(value << 8 | temp); baseCycle = clock.Now; break;
            case 0xC: temp = value; break;
            case 0xD: ccmp = (ushort)(value << 8 | temp); break;
            default: break;
            }
            Reconfigure();
        }

        private ulong Prescale
        {
            get
            {
                if((ctrla & 1) == 0)
                {
                    return 0;
                }
                switch((ctrla >> 1) & 3)
                {
                case 0: return 1;
                case 1: return 2;
                case 2: return tca?.Prescale ?? 0;
                default: return 0;
                }
            }
        }

        private int Mode => ctrlb & 7;

        private ulong Period => Mode == 7 ? (ulong)(ccmp & 0xFF) + 1 : (ulong)ccmp + 1;

        private void Advance()
        {
            var now = clock.Now;
            var p = Prescale;
            if(p == 0)
            {
                baseCycle = now;
                return;
            }
            var ticks = now / p - baseCycle / p;
            baseCycle = now;
            if(ticks == 0)
            {
                return;
            }
            var period = Period;
            if(Mode == 0 || Mode == 7)
            {
                var pos = (ulong)(Mode == 7 ? cnt & 0xFF : cnt);
                var total = pos + ticks;
                if(total >= period)
                {
                    intflags |= 1;
                }
                var newPos = total % period;
                cnt = (ushort)(Mode == 7 ? (cnt & 0xFF00) | (int)newPos : (int)newPos);
            }
            else
            {
                cnt = (ushort)(cnt + ticks);
            }
            UpdateIrq();
        }

        private void UpdateIrq()
        {
            IRQ.Set((intflags & intctrl & 1) != 0);
        }

        private void Reconfigure()
        {
            UpdateIrq();
            UpdateOutput();
            var p = Prescale;
            if(p == 0 || (Mode != 0 && Mode != 7) || ((intctrl & ~intflags & 1) == 0 && !(Mode == 7 && OutputActive)))
            {
                clock.Cancel();
                return;
            }
            var pos = (ulong)(Mode == 7 ? cnt & 0xFF : cnt);
            ulong d;
            if(Mode == 7 && OutputActive)
            {
                var duty = (ulong)(ccmp >> 8);
                d = pos < duty ? duty - pos : Period - pos;
            }
            else
            {
                d = Period - pos;
            }
            clock.ScheduleAt((baseCycle / p + Math.Max(1UL, d)) * p, () =>
            {
                Advance();
                Reconfigure();
            });
        }

        private bool OutputActive => (ctrlb & 0x10) != 0 && outPort != null;

        private void UpdateOutput()
        {
            if(outPort == null)
            {
                return;
            }
            if(Mode == 7)
            {
                var duty = ccmp >> 8;
                outLevel = (cnt & 0xFF) < duty;
            }
            outPort.SetOverride(outPin, (ctrlb & 0x10) != 0, outLevel, this);
        }

        private void Resolve()
        {
            if(resolved || string.IsNullOrEmpty(outputName))
            {
                resolved = true;
                return;
            }
            resolved = true;
            var dot = outputName.LastIndexOf('.');
            if(machine.TryGetByName("sysbus." + outputName.Substring(0, dot), out AVRxt_Port port))
            {
                outPort = port;
                outPin = int.Parse(outputName.Substring(dot + 1));
            }
        }

        private readonly IMachine machine;
        private readonly AVRxt_TCA tca;
        private readonly string outputName;
        private readonly AVR_CycleClock clock;
        private AVRxt_Port outPort;
        private int outPin;
        private byte ctrla, ctrlb, intctrl, intflags, temp;
        private ushort cnt, ccmp;
        private bool outLevel, resolved;
        private ulong baseCycle;
    }

    /// <summary>
    /// megaAVR 0-series USART (asynchronous mode): RXDATAL (+0), RXDATAH (+1), TXDATAL (+2), TXDATAH (+3), STATUS
    /// (+4: RXCIF, TXCIF, DREIF), CTRLA (+5: RXCIE, TXCIE, DREIE), CTRLB (+6: RXEN, TXEN, RXMODE CLK2X), CTRLC (+7),
    /// BAUD (+8, 64·F/(16·baud) with 6 fraction bits). Frame timing as <see cref="AVR_USART"/>. GPIO outputs:
    /// 0 RXC, 1 DRE, 2 TXC.
    /// </summary>
    public class AVRxt_USART : IBytePeripheral, IKnownSize, IUART, INumberedGPIOOutput
    {
        public AVRxt_USART(IMachine machine, long frequency = 16000000)
        {
            this.frequency = frequency;
            txClock = new AVR_CycleClock(machine, this, frequency, "tx");
            rxClock = new AVR_CycleClock(machine, this, frequency, "rx");
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 3; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public long Size => 0x10;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        [field: Transient]
        public event Action<byte> CharReceived;

        public uint BaudRate => baud == 0 ? 0 : (uint)(64.0 * frequency / (Samples * baud));

        public Bits StopBits => (ctrlc & 0x08) != 0 ? Bits.Two : Bits.One;

        public Parity ParityBit => ((ctrlc >> 4) & 3) == 2 ? Parity.Even : ((ctrlc >> 4) & 3) == 3 ? Parity.Odd : Parity.None;

        public void Reset()
        {
            txClock.Reset();
            rxClock.Reset();
            status = 0x20;  // DREIF
            ctrla = ctrlb = 0;
            ctrlc = 0x03;
            baud = 0;
            txBusy = txFull = false;
            rxFifo.Clear();
            rxPending.Clear();
            Update();
        }

        public void WriteChar(byte value)
        {
            rxPending.Enqueue(value);
            StartReceive();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0x0:
            {
                var v = rxFifo.Count > 0 ? rxFifo.Dequeue() : (byte)0;
                if(rxFifo.Count == 0)
                {
                    status &= 0x7F;
                }
                Update();
                StartReceive();
                return v;
            }
            case 0x1: return (byte)(rxFifo.Count > 0 ? 0x80 : 0);
            case 0x4: return status;
            case 0x5: return ctrla;
            case 0x6: return ctrlb;
            case 0x7: return ctrlc;
            case 0x8: return (byte)baud;
            case 0x9: return (byte)(baud >> 8);
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0x2: Transmit(value); break;
            case 0x4: status &= (byte)~(value & 0x5C); break;     // TXCIF, RXSIF, ISFIF, BDF clear by writing 1
            case 0x5: ctrla = value; break;
            case 0x6: ctrlb = value; StartReceive(); break;
            case 0x7: ctrlc = value; break;
            case 0x8: baud = (ushort)((baud & 0xFF00) | value); break;
            case 0x9: baud = (ushort)((baud & 0x00FF) | (value << 8)); break;
            default: break;
            }
            Update();
        }

        private double Samples => ((ctrlb >> 1) & 3) == 1 ? 8 : 16;

        private ulong FrameCycles
        {
            get
            {
                var bits = 1 + 5 + (ctrlc & 7) + (((ctrlc >> 4) & 3) >= 2 ? 1 : 0) + ((ctrlc & 0x08) != 0 ? 2 : 1);
                var cyclesPerBit = Math.Max(1.0, Samples * baud / 64.0);
                return (ulong)Math.Max(1, bits * cyclesPerBit);
            }
        }

        private void Transmit(byte value)
        {
            if((ctrlb & 0x40) == 0)
            {
                return;
            }
            if(!txBusy)
            {
                txShift = value;
                txBusy = true;
                txClock.Schedule(FrameCycles, OnTxDone);
            }
            else
            {
                txBuffer = value;
                txFull = true;
                status &= 0xDF;
            }
        }

        private void OnTxDone()
        {
            CharReceived?.Invoke(txShift);
            if(txFull)
            {
                txShift = txBuffer;
                txFull = false;
                status |= 0x20;
                txClock.Schedule(FrameCycles, OnTxDone);
            }
            else
            {
                txBusy = false;
                status |= 0x40;     // TXCIF
            }
            Update();
        }

        private void StartReceive()
        {
            if(rxClock.Pending || rxPending.Count == 0 || (ctrlb & 0x80) == 0)
            {
                return;
            }
            rxClock.Schedule(FrameCycles, () =>
            {
                if(rxPending.Count > 0 && (ctrlb & 0x80) != 0)
                {
                    var b = rxPending.Dequeue();
                    if(rxFifo.Count < 2)
                    {
                        rxFifo.Enqueue(b);
                        status |= 0x80;
                    }
                    Update();
                }
                StartReceive();
            });
        }

        private void Update()
        {
            Connections[0].Set((status & 0x80) != 0 && (ctrla & 0x80) != 0);
            Connections[1].Set((status & 0x20) != 0 && (ctrla & 0x20) != 0);
            Connections[2].Set((status & 0x40) != 0 && (ctrla & 0x40) != 0);
        }

        private readonly long frequency;
        private readonly AVR_CycleClock txClock, rxClock;
        private readonly Queue<byte> rxFifo = new Queue<byte>();
        private readonly Queue<byte> rxPending = new Queue<byte>();
        private byte status, ctrla, ctrlb, ctrlc, txShift, txBuffer;
        private ushort baud;
        private bool txBusy, txFull;
    }

    /// <summary>
    /// megaAVR 0-series SPI master: CTRLA (+0: MASTER, CLK2X, PRESC, ENABLE), CTRLB (+1: BUFEN, SSD, MODE),
    /// INTCTRL (+2), INTFLAGS (+3: IF, WRCOL), DATA (+4). Slaves at their chip-select pin as in <see cref="AVR_SPI"/>
    /// (address = 8 · port index + pin, porta = 0). GPIO output: transfer complete.
    /// </summary>
    public class AVRxt_SPI : SimpleContainer<ISPIPeripheral>, IBytePeripheral, IKnownSize
    {
        public AVRxt_SPI(IMachine machine, long frequency = 16000000) : base(machine)
        {
            clock = new AVR_CycleClock(machine, this, frequency, "sck");
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 0x08;

        public GPIO IRQ { get; }

        public override void Reset()
        {
            clock.Reset();
            ctrla = ctrlb = intctrl = flags = data = 0;
            busy = false;
            ifRead = false;
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0: return ctrla;
            case 1: return ctrlb;
            case 2: return intctrl;
            case 3: ifRead = (flags & 0x80) != 0; return flags;
            case 4:
                if(ifRead)
                {
                    flags &= 0x3F;
                    ifRead = false;
                    Update();
                }
                return data;
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0: ctrla = value; break;
            case 1: ctrlb = value; break;
            case 2: intctrl = value; break;
            case 3: flags &= (byte)~value; break;
            case 4:
                if(ifRead)
                {
                    flags &= 0x3F;
                    ifRead = false;
                }
                if(busy)
                {
                    flags |= 0x40;
                    break;
                }
                if((ctrla & 1) == 0)
                {
                    break;
                }
                tx = value;
                busy = true;
                var div = new ulong[] { 4, 16, 64, 128 }[(ctrla >> 1) & 3];
                if((ctrla & 0x10) != 0)
                {
                    div /= 2;
                }
                clock.Schedule(8 * div, Done);
                break;
            default: break;
            }
            Update();
        }

        private void Done()
        {
            busy = false;
            ISPIPeripheral slave = null;
            foreach(var kv in ChildCollection)
            {
                if(kv.Key < 0)
                {
                    slave = kv.Value;
                    break;
                }
                if(machine.TryGetByName("sysbus.port" + (char)('a' + kv.Key / 8), out AVR_Port port) && !port.GetPinLevel(kv.Key % 8))
                {
                    slave = kv.Value;
                    Watch(kv.Key, port, kv.Value);
                    break;
                }
            }
            data = slave != null ? slave.Transmit(tx) : (byte)0xFF;
            flags |= 0x80;
            Update();
        }

        private void Watch(int address, AVR_Port port, ISPIPeripheral slave)
        {
            if(watched.Contains(address))
            {
                return;
            }
            watched.Add(address);
            var pin = address % 8;
            port.PinChanged += (p, level) =>
            {
                if(p == pin && level)
                {
                    slave.FinishTransmission();
                }
            };
        }

        private void Update()
        {
            IRQ.Set((flags & 0x80) != 0 && (intctrl & 1) != 0);
        }

        private readonly AVR_CycleClock clock;
        private readonly HashSet<int> watched = new HashSet<int>();
        private byte ctrla, ctrlb, intctrl, flags, data, tx;
        private bool busy, ifRead;
    }

    /// <summary>
    /// megaAVR 0-series TWI host (master) mode: CTRLA (+0), MCTRLA (+3: RIEN, WIEN, ENABLE), MCTRLB (+4: FLUSH,
    /// ACKACT, MCMD), MSTATUS (+5: RIF, WIF, CLKHOLD, RXACK, ARBLOST, BUSERR, BUSSTATE), MBAUD (+6), MADDR (+7),
    /// MDATA (+8). Writing MADDR sends a (repeated) START and the address: a write address sets WIF with RXACK
    /// telling NACK; a read address of a present device reads the first byte into MDATA and sets RIF (an absent
    /// one sets WIF with RXACK). Writing MDATA sends a byte (WIF); MCMD RECVTRANS acknowledges and reads the next
    /// byte (RIF); STOP ends the transfer (bus idle). Devices at their 7-bit addresses as with <see cref="AVR_TWI"/>.
    /// The target (slave) registers are storage. GPIO output: host interrupt (RIF/WIF with RIEN/WIEN).
    /// </summary>
    public class AVRxt_TWI : SimpleContainer<II2CPeripheral>, IBytePeripheral, IKnownSize
    {
        public AVRxt_TWI(IMachine machine, long frequency = 16000000) : base(machine)
        {
            clock = new AVR_CycleClock(machine, this, frequency, "scl");
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 0x10;

        public GPIO IRQ { get; }

        public override void Reset()
        {
            clock.Reset();
            Array.Clear(regs, 0, regs.Length);
            device = null;
            writeBuffer.Clear();
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0x5: return regs[5];
            case 0x8:
            {
                var v = regs[8];
                regs[5] &= 0x3F;    // reading MDATA clears RIF/WIF
                Update();
                return v;
            }
            default: return offset < 0x10 ? regs[offset] : (byte)0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0x4:
                regs[4] = (byte)(value & 0x04);
                if((value & 0x08) != 0)
                {
                    Flush();    // FLUSH
                    break;
                }
                Command(value & 3, (value & 0x04) != 0);
                break;
            case 0x5:
                regs[5] &= (byte)~(value & 0xCC);   // RIF, WIF, ARBLOST, BUSERR
                if((value & 3) != 0)
                {
                    regs[5] = (byte)((regs[5] & 0xFC) | (value & 3));   // BUSSTATE (forced idle: 1)
                }
                break;
            case 0x7:
                regs[7] = value;
                Address(value);
                break;
            case 0x8:
                regs[8] = value;
                regs[5] &= 0x3F;
                if(device != null)
                {
                    writeBuffer.Add(value);
                }
                Complete(0x40, device == null);
                break;
            default:
                if(offset < 0x10)
                {
                    regs[offset] = value;
                }
                break;
            }
            Update();
        }

        private ulong ByteCycles => 9UL * (10 + 2UL * regs[6]);

        private void Address(byte addr)
        {
            regs[5] &= 0x3F;
            FlushWrite(false);
            TryGetByAddress(addr >> 1, out device);
            if((addr & 1) == 0)
            {
                Complete(0x40, device == null);
                return;
            }
            if(device == null)
            {
                Complete(0x40, true);   // read address not acknowledged: WIF and RXACK
                return;
            }
            ReceiveNext();
        }

        private void ReceiveNext()
        {
            var b = device.Read(1);
            var value = b.Length > 0 ? b[0] : (byte)0xFF;
            clock.Schedule(ByteCycles, () =>
            {
                regs[8] = value;
                regs[5] = (byte)((regs[5] & 0x03) | 0x80 | 0x20);  // RIF, CLKHOLD
                regs[5] = (byte)((regs[5] & 0xFC) | 0x02);          // bus owned
                Update();
            });
        }

        private void Command(int mcmd, bool nack)
        {
            switch(mcmd)
            {
            case 1:     // repeated START: the next MADDR write does it
                break;
            case 2:     // RECVTRANS
                regs[5] &= 0x1F;
                if(device != null && !nack)
                {
                    ReceiveNext();
                }
                break;
            case 3:     // STOP
                Flush();
                regs[5] = (byte)((regs[5] & 0x1C) | 0x01);
                break;
            default:
                break;
            }
        }

        private void Complete(byte flag, bool nack)
        {
            clock.Schedule(ByteCycles, () =>
            {
                regs[5] = (byte)((regs[5] & 0x03) | flag | 0x20 | (nack ? 0x10 : 0));
                regs[5] = (byte)((regs[5] & 0xFC) | 0x02);
                Update();
            });
        }

        private void FlushWrite(bool stop)
        {
            if(device != null && writeBuffer.Count > 0)
            {
                device.Write(writeBuffer.ToArray());
            }
            writeBuffer.Clear();
        }

        private void Flush()
        {
            FlushWrite(true);
            device?.FinishTransmission();
            device = null;
        }

        private void Update()
        {
            var m = regs[3];
            IRQ.Set(((regs[5] & 0x80) != 0 && (m & 0x80) != 0) || ((regs[5] & 0x40) != 0 && (m & 0x40) != 0));
        }

        private readonly AVR_CycleClock clock;
        private readonly byte[] regs = new byte[0x10];
        private readonly List<byte> writeBuffer = new List<byte>();
        private II2CPeripheral device;
    }

    /// <summary>
    /// megaAVR 0-series ADC0 with the VREF reference selection: CTRLA (+0: ENABLE, RESSEL 8/10 bit, FREERUN),
    /// CTRLB (+1: SAMPNUM accumulation), CTRLC (+2: PRESC, REFSEL internal/VDD/VREFA), MUXPOS (+6), COMMAND
    /// (+8: STCONV), INTCTRL (+0x0A), INTFLAGS (+0x0B: RESRDY), RES (+0x10). The internal reference is chosen in
    /// VREF.CTRLA (<paramref name="vref"/>, ADC0REFSEL 0.55/1.1/2.5/4.3/1.5 V). A conversion takes 13 ADC
    /// clocks plus the sample time per accumulated sample. Inputs: <see cref="SetVoltage"/> per AIN channel,
    /// internal channels DACREF/temperature/GND. GPIO output: RESRDY.
    /// </summary>
    public class AVRxt_ADC : IBytePeripheral, IKnownSize, Parts.IAnalogInputs
    {
        public AVRxt_ADC(IMachine machine, AVRxt_SystemBlock vref = null, long frequency = 16000000)
        {
            this.vref = vref;
            clock = new AVR_CycleClock(machine, this, frequency, "adc");
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 0x18;

        public GPIO IRQ { get; }

        public double Supply { get; set; } = 5.0;
        public double ExternalReference { get; set; } = 5.0;
        public double Temperature { get; set; } = 25.0;

        public void SetVoltage(int channel, double volts)
        {
            if(channel >= 0 && channel < voltages.Length)
            {
                voltages[channel] = volts;
            }
        }

        public void Reset()
        {
            clock.Reset();
            Array.Clear(regs, 0, regs.Length);
            result = 0;
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0x8: return (byte)(clock.Pending ? 1 : 0);
            case 0x10: return (byte)result;
            case 0x11: regs[0x0B] &= 0xFE; Update(); return (byte)(result >> 8);
            default: return offset < 0x18 ? regs[offset] : (byte)0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0x8:
                if((value & 1) != 0 && (regs[0] & 1) != 0 && !clock.Pending)
                {
                    Start();
                }
                break;
            case 0x0B: regs[0x0B] &= (byte)~value; break;
            default:
                if(offset < 0x18)
                {
                    regs[offset] = value;
                }
                if(offset == 0 && (value & 0x03) == 0x03 && !clock.Pending)
                {
                    Start();    // free running
                }
                break;
            }
            Update();
        }

        private void Start()
        {
            var presc = 2UL << (regs[2] & 7);
            var samples = 1UL << (regs[1] & 7);
            var clocks = samples * (13UL + (ulong)(regs[5] & 0x1F));
            clock.Schedule(clocks * presc, Done);
        }

        private double Reference
        {
            get
            {
                switch((regs[2] >> 4) & 3)
                {
                case 1: return Supply;
                case 2: return ExternalReference;
                default:
                {
                    var sel = vref != null ? (vref.ReadByte(0) & 7) : 1;
                    return new[] { 0.55, 1.1, 2.5, 4.3, 1.5, 1.1, 1.1, 4.3 }[sel];
                }
                }
            }
        }

        private void Done()
        {
            var mux = regs[6] & 0x1F;
            double vin;
            switch(mux)
            {
            case 0x1C: vin = 0; break;                                          // DACREF0
            case 0x1E: vin = 0.2 + (Temperature + 273.15) * 1.0e-3 * 0.4; break;   // temperature sensor (approximate)
            case 0x1F: vin = 0; break;                                          // GND
            default: vin = mux < voltages.Length ? voltages[mux] : 0; break;
            }
            var ten = (regs[0] & 0x04) == 0;
            var max = ten ? 1023 : 255;
            var code = (int)Math.Floor(vin / Reference * (max + 1));
            code = Math.Max(0, Math.Min(max, code));
            var samples = 1 << (regs[1] & 7);
            result = (ushort)Math.Min(0xFFFF, code * samples);
            regs[0x0B] |= 1;
            Update();
            if((regs[0] & 0x03) == 0x03)
            {
                Start();
            }
        }

        private void Update()
        {
            IRQ.Set((regs[0x0B] & regs[0x0A] & 1) != 0);
        }

        private readonly AVRxt_SystemBlock vref;
        private readonly AVR_CycleClock clock;
        private readonly byte[] regs = new byte[0x18];
        private readonly double[] voltages = new double[16];
        private ushort result;
    }

    /// <summary>
    /// megaAVR 0-series NVMCTRL with the data EEPROM: NVMCTRL registers (CTRLA command, CTRLB, STATUS EEBUSY/FBUSY,
    /// INTCTRL, INTFLAGS EEREADY, DATA, ADDR) at the main registration and the EEPROM mapped into data space
    /// through <see cref="AVRxt_EepromWindow"/>. Writes to the window go to the page buffer; the commands ERWP
    /// (3), WP (1), ER (2), PBC (4), EEER (6) program it (4 ms), with EEBUSY set meanwhile.
    /// </summary>
    public class AVRxt_NVMCTRL : IBytePeripheral, IKnownSize
    {
        public AVRxt_NVMCTRL(IMachine machine, int eepromSize = 256, long frequency = 16000000)
        {
            this.frequency = frequency;
            eeprom = Enumerable.Repeat((byte)0xFF, eepromSize).ToArray();
            buffer = new byte?[eepromSize];
            clock = new AVR_CycleClock(machine, this, frequency, "nvm");
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 0x10;

        public GPIO IRQ { get; }

        public byte[] Eeprom => eeprom;

        public void Reset()
        {
            clock.Reset();
            Array.Clear(regs, 0, regs.Length);
            for(var i = 0; i < buffer.Length; i++)
            {
                buffer[i] = null;
            }
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0x2: return (byte)(clock.Pending ? 0x02 : 0x00);
            case 0x4: return (byte)(clock.Pending ? 0 : 1);
            default: return offset < 0x10 ? regs[offset] : (byte)0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset == 0)
            {
                Command(value & 7);
                return;
            }
            if(offset < 0x10)
            {
                regs[offset] = value;
            }
            IRQ.Set((regs[3] & 1) != 0 && !clock.Pending);
        }

        public byte EepromRead(int address) => eeprom[address % eeprom.Length];

        public void EepromWrite(int address, byte value)
        {
            buffer[address % eeprom.Length] = value;
        }

        private void Command(int cmd)
        {
            switch(cmd)
            {
            case 1: case 2: case 3: case 6:
                for(var i = 0; i < eeprom.Length; i++)
                {
                    var erase = cmd == 2 || cmd == 3 || cmd == 6;
                    if(cmd == 6 || (buffer[i].HasValue && erase))
                    {
                        eeprom[i] = 0xFF;
                    }
                    if(buffer[i].HasValue && cmd != 2 && cmd != 6)
                    {
                        eeprom[i] &= buffer[i].Value;
                    }
                    buffer[i] = null;
                }
                clock.Schedule((ulong)(0.004 * frequency), () => IRQ.Set((regs[3] & 1) != 0));
                break;
            case 4:
                for(var i = 0; i < buffer.Length; i++)
                {
                    buffer[i] = null;
                }
                break;
            default:
                break;
            }
            IRQ.Set(false);
        }

        private readonly long frequency;
        private readonly byte[] eeprom;
        private readonly byte?[] buffer;
        private readonly AVR_CycleClock clock;
        private readonly byte[] regs = new byte[0x10];
    }

    /// <summary>The data-space EEPROM window of <see cref="AVRxt_NVMCTRL"/> (reads the EEPROM, writes the page buffer).</summary>
    public class AVRxt_EepromWindow : IBytePeripheral, IKnownSize
    {
        public AVRxt_EepromWindow(AVRxt_NVMCTRL nvm, long size = 256)
        {
            this.nvm = nvm;
            this.size = size;
        }

        public long Size => size;

        public void Reset()
        {
        }

        public byte ReadByte(long offset) => nvm.EepromRead((int)offset);

        public void WriteByte(long offset, byte value) => nvm.EepromWrite((int)offset, value);

        private readonly AVRxt_NVMCTRL nvm;
        private readonly long size;
    }

    /// <summary>
    /// Read-only signature row and fuses of a megaAVR 0-series part: device ID (<paramref name="deviceId"/>,
    /// 1E 96 51 for the ATmega4809), serial number, temperature calibration, and the fuse bytes (OSCCFG etc.)
    /// written with <c>Poke</c>.
    /// </summary>
    public class AVRxt_SignatureRow : IBytePeripheral, IKnownSize
    {
        public AVRxt_SignatureRow(uint deviceId = 0x1E9651, long size = 0x40)
        {
            data = new byte[size];
            data[0] = (byte)(deviceId >> 16);
            data[1] = (byte)(deviceId >> 8);
            data[2] = (byte)deviceId;
            for(var i = 3; i < 13; i++)
            {
                data[i] = (byte)(0x30 + i);     // serial number
            }
            data[0x20] = 0x80;      // TEMPSENSE0
            data[0x21] = 0x14;      // TEMPSENSE1
        }

        public long Size => data.Length;

        public void Reset()
        {
        }

        public void Poke(int offset, byte value)
        {
            data[offset] = value;
        }

        public byte ReadByte(long offset) => offset < data.Length ? data[offset] : (byte)0;

        public void WriteByte(long offset, byte value)
        {
        }

        private readonly byte[] data;
    }
}
