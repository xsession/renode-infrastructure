//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.M68K
{
    /// <summary>An interrupt source of a 68300 module: its request level and arbitration number, and the vector it
    /// supplies in the acknowledge cycle.</summary>
    public interface IMC68300InterruptSource
    {
        /// <summary>The level of its pending request, 0 for none.</summary>
        int RequestLevel { get; }

        /// <summary>The module's IARB (1..15; 0 means it does not arbitrate).</summary>
        int Arbitration { get; }

        /// <summary>The acknowledge cycle won by this module at <paramref name="level"/>: the vector number.</summary>
        int Acknowledge(int level);
    }

    /// <summary>
    /// Registers of a 68300 module: 16-bit, big-endian byte lanes (byte offset 0 is bits 15-8). Long accesses are two
    /// word accesses.
    /// </summary>
    public abstract class MC68300Module : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public abstract long Size { get; }

        public abstract void Reset();

        public uint ReadDoubleWord(long offset)
        {
            return (uint)ReadWord(offset) << 16 | ReadWord(offset + 2);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteWord(offset, (ushort)(value >> 16));
            WriteWord(offset + 2, (ushort)value);
        }

        public ushort ReadWord(long offset)
        {
            return Read(offset & ~1L, 0xFFFF);
        }

        public void WriteWord(long offset, ushort value)
        {
            Write(offset & ~1L, value, 0xFFFF);
        }

        public byte ReadByte(long offset)
        {
            var w = Read(offset & ~1L, (offset & 1) != 0 ? (ushort)0x00FF : (ushort)0xFF00);
            return (byte)((offset & 1) != 0 ? w : w >> 8);
        }

        public void WriteByte(long offset, byte value)
        {
            if((offset & 1) != 0)
            {
                Write(offset & ~1L, value, 0x00FF);
            }
            else
            {
                Write(offset & ~1L, (ushort)(value << 8), 0xFF00);
            }
        }

        /// <summary>Read the register at the even <paramref name="offset"/>; <paramref name="lanes"/> are the bytes read.</summary>
        protected abstract ushort Read(long offset, ushort lanes);

        /// <summary>Write the bits <paramref name="mask"/> of the register at the even <paramref name="offset"/>.</summary>
        protected abstract void Write(long offset, ushort value, ushort mask);

        protected static ushort Merge(ushort old, ushort value, ushort mask)
        {
            return (ushort)((old & ~mask) | (value & mask));
        }
    }

    /// <summary>
    /// MC68331 system integration module (SIM, MC68331 User's Manual section 4 and appendix D.3), $YFFA00-$YFFA7F:
    /// SIMCR, SYNCR (the synthesizer reports lock at once), RSR, ports E/F/C, SYPCR, the periodic interrupt timer
    /// (PICR/PITR), the software watchdog (SWSR), chip-select registers (kept; the memory map comes from the platform).
    ///
    /// It is also the interrupt arbiter: the PIT, the modules registered with <see cref="RegisterSource"/> (GPT, QSM)
    /// and the IRQ1-7 pins (GPIO inputs 1..7, active high here, autovectored) set the CPU's request level; in the
    /// acknowledge cycle the source at that level with the highest IARB supplies its vector, an IRQ pin the
    /// autovector, and nothing the spurious vector.
    ///
    /// The system clock follows SYNCR: fsys = fref x 4 (Y + 1) x 2^(2W + X) with the reference <see cref="ReferenceFrequency"/>
    /// (32.768 kHz crystal by default); <see cref="ClockChanged"/> tells the modules.
    /// </summary>
    public class MC68331_SIM : MC68300Module, IGPIOReceiver, IMC68300InterruptSource
    {
        public MC68331_SIM(IMachine machine, CPU32 cpu, long referenceFrequency = 32768)
        {
            this.machine = machine;
            this.cpu = cpu;
            ReferenceFrequency = referenceFrequency;
            pit = new LimitTimer(machine.ClockSource, (ulong)Math.Max(1, referenceFrequency / 4), this, "pit", 1, Direction.Ascending,
                enabled: false, workMode: WorkMode.Periodic, eventEnabled: true);
            pit.LimitReached += () =>
            {
                pitPending = true;
                Update();
            };
            watchdog = new LimitTimer(machine.ClockSource, (ulong)Math.Max(1, referenceFrequency), this, "watchdog", 512, Direction.Ascending,
                enabled: false, workMode: WorkMode.OneShot, eventEnabled: true);
            watchdog.LimitReached += WatchdogTimeout;
            cpu.InterruptAcknowledge = AcknowledgeCycle;
            Reset();
        }

        public override long Size => 0x80;

        /// <summary>The crystal (or external clock) frequency.</summary>
        public long ReferenceFrequency { get; }

        /// <summary>When the software watchdog times out: reset the machine (true) or only log it.</summary>
        public bool WatchdogResets { get; set; } = true;

        public int WatchdogTimeouts { get; private set; }

        /// <summary>The system clock from SYNCR.</summary>
        public long SystemFrequency
        {
            get
            {
                var w = (syncr >> 15) & 1;
                var x = (syncr >> 14) & 1;
                var y = (syncr >> 8) & 0x3F;
                return ReferenceFrequency * 4 * (y + 1) * (1L << (2 * w + x));
            }
        }

        public event Action<long> ClockChanged;

        public int Arbitration => simcr & 0xF;

        public int RequestLevel => pitPending ? (picr >> 8) & 7 : 0;

        public void RegisterSource(IMC68300InterruptSource source)
        {
            sources.Add(source);
        }

        public override void Reset()
        {
            simcr = 0x00CF;
            syncr = 0x3F00;
            rsr = 0xC0;                         // EXT and POW: power-on reset
            sypcr = 0x80;                       // software watchdog enabled
            sypcrWritten = false;
            picr = 0x000F;
            pitr = 0;
            portE = portF = 0;
            ddrE = ddrF = 0;
            pepar = pfpar = 0;
            portC = 0;
            Array.Clear(chipSelects, 0, chipSelects.Length);
            cspar0 = 0x3FFF;
            cspar1 = 0x03FF;
            chipSelects[0] = 0x0003;            // CSBARBT: base 0, 1 Mbyte
            chipSelects[1] = 0x7870;            // CSORBT
            lastService = 0;
            pitPending = false;
            irqPins = 0;
            pit.Enabled = false;
            ScheduleWatchdog();
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 1 || number > 7)
            {
                this.Log(LogLevel.Warning, "No IRQ{0} pin", number);
                return;
            }
            var mask = 1 << number;
            irqPins = value ? irqPins | mask : irqPins & ~mask;
            Update();
        }

        /// <summary>Request level and vector of the acknowledge cycle (CPU callback).</summary>
        public int AcknowledgeCycle(int level)
        {
            IMC68300InterruptSource winner = null;
            foreach(var s in sources.Concat(new IMC68300InterruptSource[] { this }))
            {
                if(s.RequestLevel == level && s.Arbitration > 0 && (winner == null || s.Arbitration > winner.Arbitration))
                {
                    winner = s;
                }
            }
            int vector;
            if(winner != null)
            {
                vector = winner.Acknowledge(level);
            }
            else if((irqPins & (1 << level)) != 0)
            {
                vector = -1;                    // autovector
            }
            else
            {
                vector = 24;                    // spurious
                this.Log(LogLevel.Warning, "Spurious interrupt at level {0}", level);
            }
            Update();
            return vector;
        }

        int IMC68300InterruptSource.Acknowledge(int level)
        {
            pitPending = false;
            return picr & 0xFF;
        }

        /// <summary>Recompute the request level from all sources.</summary>
        public void Update()
        {
            var level = RequestLevel;
            foreach(var s in sources)
            {
                level = Math.Max(level, s.RequestLevel);
            }
            for(var i = 7; i > level; i--)
            {
                if((irqPins & (1 << i)) != 0)
                {
                    level = i;
                    break;
                }
            }
            if(level != lastLevel)
            {
                lastLevel = level;
                cpu.SetInterruptLevel(level);
            }
        }

        protected override ushort Read(long offset, ushort lanes)
        {
            switch(offset)
            {
            case 0x00: return simcr;
            case 0x04: return (ushort)(syncr | 0x08);   // SLOCK
            case 0x06: return rsr;
            case 0x10: case 0x12: return portE;
            case 0x14: return ddrE;            // DDRE $15, PEPAR $17: the low bytes of $14/$16
            case 0x16: return pepar;
            case 0x18: case 0x1A: return (ushort)(portF | (ushort)(irqPins & 0xFE));
            case 0x1C: return ddrF;
            case 0x1E: return pfpar;
            case 0x20: return sypcr;
            case 0x22: return picr;
            case 0x24: return pitr;
            case 0x26: return 0;
            case 0x40: return portC;
            case 0x44: return cspar0;
            case 0x46: return cspar1;
            }
            if(offset >= 0x48 && offset < 0x78)
            {
                return chipSelects[(offset - 0x48) / 2];
            }
            return 0;
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00:
                simcr = (ushort)(Merge(simcr, value, mask) & 0xFACF);
                return;
            case 0x04:
            {
                var old = SystemFrequency;
                syncr = (ushort)(Merge(syncr, value, mask) & 0xFF87);
                if(SystemFrequency != old)
                {
                    this.Log(LogLevel.Info, "System clock {0} Hz", SystemFrequency);
                    ClockChanged?.Invoke(SystemFrequency);
                }
                return;
            }
            case 0x10: case 0x12: portE = (ushort)(Merge(portE, value, mask) & 0xFF); return;
            case 0x14: ddrE = (ushort)(Merge(ddrE, value, mask) & 0xFF); return;
            case 0x16: pepar = (ushort)(Merge(pepar, value, mask) & 0xFF); return;
            case 0x18: case 0x1A: portF = (ushort)(Merge(portF, value, mask) & 0xFF); return;
            case 0x1C: ddrF = (ushort)(Merge(ddrF, value, mask) & 0xFF); return;
            case 0x1E: pfpar = (ushort)(Merge(pfpar, value, mask) & 0xFF); return;
            case 0x20:
                if(sypcrWritten)
                {
                    this.Log(LogLevel.Debug, "SYPCR is write-once: ignored");
                    return;
                }
                sypcrWritten = true;
                sypcr = (ushort)(Merge(sypcr, value, mask) & 0xFF);
                ScheduleWatchdog();
                return;
            case 0x22:
                picr = (ushort)(Merge(picr, value, mask) & 0x07FF);
                Update();
                return;
            case 0x24:
                pitr = (ushort)(Merge(pitr, value, mask) & 0x01FF);
                SchedulePit();
                return;
            case 0x26:
                if((mask & 0xFF) != 0)
                {
                    var b = value & 0xFF;
                    if(b == 0x55)
                    {
                        lastService = 0x55;
                    }
                    else if(b == 0xAA && lastService == 0x55)
                    {
                        lastService = 0;
                        ScheduleWatchdog();
                    }
                    else
                    {
                        lastService = 0;
                    }
                }
                return;
            case 0x40: portC = (ushort)(Merge(portC, value, mask) & 0x7F); return;
            case 0x44: cspar0 = Merge(cspar0, value, mask); return;
            case 0x46: cspar1 = Merge(cspar1, value, mask); return;
            }
            if(offset >= 0x48 && offset < 0x78)
            {
                var i = (offset - 0x48) / 2;
                chipSelects[i] = Merge(chipSelects[i], value, mask);
                return;
            }
            this.Log(LogLevel.Debug, "Write to unhandled SIM register 0x{0:X}: 0x{1:X}", offset, value);
        }

        private void SchedulePit()
        {
            var modulus = pitr & 0xFF;
            pit.Enabled = false;
            if(modulus == 0)
            {
                return;
            }
            // period = PITM x (512 with PTP) x 4 / fref
            pit.Value = 0;
            pit.Limit = (ulong)(modulus * ((pitr & 0x100) != 0 ? 512 : 1));
            pit.Enabled = true;
        }

        private void ScheduleWatchdog()
        {
            watchdog.Enabled = false;
            if((sypcr & 0x80) == 0)
            {
                return;
            }
            // timeout ratio of the reference clock: 2^9, 2^11, 2^13, 2^15 (x 2^9 with SWP)
            var swt = (sypcr >> 4) & 3;
            var ratio = 1UL << (9 + 2 * swt + ((sypcr & 0x40) != 0 ? 9 : 0));
            watchdog.Value = 0;
            watchdog.Limit = ratio;
            watchdog.Enabled = true;
        }

        private void WatchdogTimeout()
        {
            WatchdogTimeouts++;
            this.Log(LogLevel.Warning, "Software watchdog timeout");
            if(WatchdogResets)
            {
                machine.RequestReset();
            }
        }

        private readonly IMachine machine;
        private readonly CPU32 cpu;
        private readonly LimitTimer pit;
        private readonly LimitTimer watchdog;
        private readonly List<IMC68300InterruptSource> sources = new List<IMC68300InterruptSource>();
        private readonly ushort[] chipSelects = new ushort[24];
        private ushort simcr, syncr, rsr, sypcr, picr, pitr, portE, portF, ddrE, ddrF, pepar, pfpar, portC, cspar0, cspar1;
        private bool sypcrWritten, pitPending;
        private int lastService, irqPins, lastLevel = -1;
    }

    /// <summary>
    /// MC68331 general-purpose timer (GPT, MC68331 User's Manual section 7, GPT Reference Manual), $YFF900-$YFF93F:
    /// TCNT counts the system clock divided by 4..256 (TMSK2 CPR); output compares OC1-OC4 and OC5 (PACTL I4/O5 = 0)
    /// set their flags on a match and drive their pins as TCTL1 and OC1M/OC1D say (port GP bits 3-7, GPIO outputs
    /// 0-7); input captures IC1-IC3 and IC4 (GPIO inputs 0-2, 3) latch TCNT on the TCTL2 edges; TOF on overflow.
    /// Flags clear when written with 0 (bits written 1 keep). Interrupts: ICR level, IVBA:source (Table 7-2), the
    /// source selected by IPA first, then IC1 ... PAI. The PWM unit and the pulse accumulator keep their registers
    /// (PACNT counts the PAI input, GPIO 8, edges when enabled); the PWM outputs are not modelled.
    /// </summary>
    public class MC68331_GPT : MC68300Module, IGPIOReceiver, INumberedGPIOOutput, IMC68300InterruptSource
    {
        public MC68331_GPT(IMachine machine, MC68331_SIM sim)
        {
            this.sim = sim;
            counter = new LimitTimer(machine.ClockSource, (ulong)(sim.SystemFrequency / 4), this, "tcnt", 0x10000, Direction.Ascending,
                enabled: true, workMode: WorkMode.Periodic, eventEnabled: true);
            counter.LimitReached += () =>
            {
                tflg |= TOF;
                Update();
            };
            compare = new LimitTimer(machine.ClockSource, (ulong)(sim.SystemFrequency / 4), this, "compare", 0x10000, Direction.Ascending,
                enabled: false, workMode: WorkMode.OneShot, eventEnabled: true);
            compare.LimitReached += OnCompare;
            var pins = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 8; i++)
            {
                pins[i] = new GPIO();
            }
            Connections = pins;
            sim.RegisterSource(this);
            sim.ClockChanged += f => SetClock();
            Reset();
        }

        public override long Size => 0x40;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>The timer counter now.</summary>
        public ushort TCNT => (ushort)counter.Value;

        public int Arbitration => gptmcr & 0xF;

        public int RequestLevel => Pending() >= 0 ? (icr >> 8) & 7 : 0;

        public int Acknowledge(int level)
        {
            var s = Pending();
            return (icr & 0xF0) | (s < 0 ? 0 : s);
        }

        public override void Reset()
        {
            gptmcr = 0x0080;
            icr = 0;
            ddrgp = portgp = 0;
            oc1m = oc1d = 0;
            pactl = 0;
            pacnt = 0;
            Array.Clear(tic, 0, tic.Length);
            for(var i = 0; i < toc.Length; i++)
            {
                toc[i] = 0xFFFF;
            }
            tctl1 = tctl2 = 0;
            tmsk = tflg = 0;
            pwmc = 0;
            pwma = pwmb = 0;
            inputs = 0;
            SetClock();
            counter.Value = 0;
            UpdatePins();
            Update();
        }

        public void OnGPIO(int number, bool value)
        {
            var old = (inputs >> number) & 1;
            inputs = value ? inputs | (1 << number) : inputs & ~(1 << number);
            if(old == (value ? 1 : 0))
            {
                return;
            }
            // IC1-IC3: inputs 0-2 (EDGE1-3 in TCTL2 bits 1:0, 3:2, 5:4); IC4: input 3 (EDGE4, bits 7:6) when I4/O5 is set
            if(number <= 3)
            {
                var edge = (tctl2 >> (2 * number)) & 3;
                var hit = edge == 3 || (edge == 1 && value) || (edge == 2 && !value);
                if(hit && (number < 3 || (pactl & 0x0400) != 0))
                {
                    if(number < 3)
                    {
                        tic[number] = TCNT;
                        tflg |= (ushort)(0x0100 << number);
                    }
                    else
                    {
                        toc[4] = TCNT;
                        tflg |= 0x8000;
                    }
                    Update();
                }
            }
            else if(number == 8 && (pactl & 0x4000) != 0)
            {
                var rising = (pactl & 0x1000) != 0;
                if(value == rising)
                {
                    pacnt = (byte)(pacnt + 1);
                    tflg |= PAIF;
                    if(pacnt == 0)
                    {
                        tflg |= PAOVF;
                    }
                    Update();
                }
            }
        }

        protected override ushort Read(long offset, ushort lanes)
        {
            switch(offset)
            {
            case 0x00: return gptmcr;
            case 0x04: return icr;
            case 0x06: return (ushort)(ddrgp << 8 | PortValue());
            case 0x08: return (ushort)(oc1m << 8 | oc1d);
            case 0x0A: return TCNT;
            case 0x0C: return (ushort)((pactl & 0x7F00) | ((inputs >> 8) & 1) << 15 | pacnt);
            case 0x0E: case 0x10: case 0x12: return tic[(offset - 0x0E) / 2];
            case 0x14: case 0x16: case 0x18: case 0x1A: case 0x1C: return toc[(offset - 0x14) / 2];
            case 0x1E: return (ushort)(tctl1 << 8 | tctl2);
            case 0x20: return tmsk;
            case 0x22: return tflg;
            case 0x24: return pwmc;
            case 0x26: return (ushort)(pwma << 8 | pwmb);
            case 0x28: return 0;
            case 0x2A: return (ushort)(pwma << 8 | pwmb);
            case 0x2C: return (ushort)(TCNT & 0x1FF);
            }
            return 0;
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00: gptmcr = (ushort)(Merge(gptmcr, value, mask) & 0xF88F); break;
            case 0x04: icr = (ushort)(Merge(icr, value, mask) & 0xF7F0); break;
            case 0x06:
            {
                var v = Merge((ushort)(ddrgp << 8 | portgp), value, mask);
                ddrgp = (byte)(v >> 8);
                portgp = (byte)v;
                UpdatePins();
                break;
            }
            case 0x08:
            {
                var v = Merge((ushort)(oc1m << 8 | oc1d), value, mask);
                oc1m = (byte)((v >> 8) & 0xF8);
                oc1d = (byte)(v & 0xF8);
                break;
            }
            case 0x0A:
                break;                          // TCNT is read-only (test mode only)
            case 0x0C:
            {
                var v = Merge((ushort)(pactl << 0 | pacnt), value, mask);
                pactl = (ushort)(v & 0x7F00);
                pacnt = (byte)v;
                break;
            }
            case 0x14: case 0x16: case 0x18: case 0x1A: case 0x1C:
            {
                var i = (offset - 0x14) / 2;
                toc[i] = Merge(toc[i], value, mask);
                ScheduleCompare();
                break;
            }
            case 0x1E:
            {
                var v = Merge((ushort)(tctl1 << 8 | tctl2), value, mask);
                tctl1 = (byte)(v >> 8);
                tctl2 = (byte)v;
                break;
            }
            case 0x20:
            {
                var old = tmsk & 7;
                tmsk = (ushort)(Merge(tmsk, value, mask) & 0xFFBF);
                if((tmsk & 7) != old)
                {
                    SetClock();
                }
                break;
            }
            case 0x22:
                // a flag clears when written with 0
                tflg = (ushort)(tflg & ~(mask & ~value & 0xFFB0));
                break;
            case 0x24:
            {
                var v = Merge(pwmc, value, mask);
                if((mask & 0xF800) != 0)
                {
                    ForceCompare((v >> 11) & 0x1F);
                }
                pwmc = (ushort)(v & 0x07FF);
                break;
            }
            case 0x26:
            {
                var v = Merge((ushort)(pwma << 8 | pwmb), value, mask);
                pwma = (byte)(v >> 8);
                pwmb = (byte)v;
                break;
            }
            default:
                this.Log(LogLevel.Debug, "Write to unhandled GPT register 0x{0:X}: 0x{1:X}", offset, value);
                return;
            }
            Update();
        }

        private void SetClock()
        {
            var div = (tmsk & 7) == 7 ? 4 : 4 << (tmsk & 7);   // PCLK (external clock) is not modelled: /4
            var f = (ulong)Math.Max(1, sim.SystemFrequency / div);
            var value = counter.Value;
            counter.Frequency = f;
            compare.Frequency = f;
            counter.Value = value;
            ScheduleCompare();
        }

        private void ScheduleCompare()
        {
            compare.Enabled = false;
            ulong best = 0x10000;
            var now = (ulong)TCNT;
            for(var i = 0; i < 5; i++)
            {
                if(i == 4 && (pactl & 0x0400) != 0)
                {
                    continue;                   // IC4 mode
                }
                var d = ((ulong)toc[i] - now) & 0xFFFF;
                if(d == 0)
                {
                    d = 0x10000;
                }
                best = Math.Min(best, d);
            }
            compare.Value = 0;
            compare.Limit = best;
            compare.Enabled = true;
        }

        private void OnCompare()
        {
            var now = TCNT;
            var matched = 0;
            for(var i = 0; i < 5; i++)
            {
                if(i == 4 && (pactl & 0x0400) != 0)
                {
                    continue;
                }
                if(toc[i] == now)
                {
                    matched |= 1 << i;
                }
            }
            if(matched != 0)
            {
                ForceCompare(matched, true);
            }
            ScheduleCompare();
        }

        /// <summary>Output compare events (bit 0 = OC1 ... bit 4 = OC5); a forced compare sets no flag.</summary>
        private void ForceCompare(int which, bool setFlags = false)
        {
            for(var i = 0; i < 5; i++)
            {
                if((which & (1 << i)) == 0)
                {
                    continue;
                }
                if(setFlags)
                {
                    tflg |= (ushort)(i == 4 ? 0x8000 : 0x0800 << i);
                }
                if(i == 0)
                {
                    // OC1 drives the pins selected in OC1M (OC1-OC5 = PGP3-7) with OC1D
                    portgp = (byte)((portgp & ~oc1m) | (oc1d & oc1m));
                }
                else
                {
                    // TCTL1: OM/OL pairs for OC5 (bits 7:6) ... OC2 (bits 1:0)
                    var shift = 2 * (i - 1);
                    var action = (tctl1 >> shift) & 3;
                    var bit = 1 << (3 + i);
                    switch(action)
                    {
                    case 1: portgp ^= (byte)bit; break;
                    case 2: portgp &= (byte)~bit; break;
                    case 3: portgp |= (byte)bit; break;
                    }
                }
            }
            UpdatePins();
            Update();
        }

        private int PortValue()
        {
            return (portgp & ddrgp) | (inputs & ~ddrgp & 0xFF);
        }

        private void UpdatePins()
        {
            for(var i = 0; i < 8; i++)
            {
                Connections[i].Set(((portgp >> i) & 1) != 0);
            }
        }

        /// <summary>The source number of the highest-priority enabled pending request, -1 for none.</summary>
        private int Pending()
        {
            var active = tflg & tmsk;
            var pending = new bool[12];
            for(var i = 0; i < 3; i++)
            {
                pending[1 + i] = (active & (0x0100 << i)) != 0;       // IC1-IC3
            }
            // OC1 bit 11 ... OC4 bit 14, IC4/OC5 bit 15
            pending[4] = (active & 0x0800) != 0;
            pending[5] = (active & 0x1000) != 0;
            pending[6] = (active & 0x2000) != 0;
            pending[7] = (active & 0x4000) != 0;
            pending[8] = (active & 0x8000) != 0;
            pending[9] = (active & TOF) != 0;
            pending[10] = (active & PAOVF) != 0;
            pending[11] = (active & PAIF) != 0;
            var adjusted = (icr >> 12) & 0xF;
            if(adjusted >= 1 && adjusted <= 11 && pending[adjusted])
            {
                return adjusted;
            }
            for(var i = 1; i < 12; i++)
            {
                if(pending[i])
                {
                    return i;
                }
            }
            return -1;
        }

        private void Update()
        {
            sim.Update();
        }

        private readonly MC68331_SIM sim;
        private readonly LimitTimer counter;
        private readonly LimitTimer compare;
        private readonly ushort[] tic = new ushort[3];
        private readonly ushort[] toc = new ushort[5];             // TOC1-TOC4, TI4/O5
        private ushort gptmcr, icr, pactl, tmsk, tflg, pwmc;
        private byte ddrgp, portgp, oc1m, oc1d, pacnt, tctl1, tctl2, pwma, pwmb;
        private int inputs;

        private const ushort TOF = 0x0080;
        private const ushort PAOVF = 0x0020;
        private const ushort PAIF = 0x0010;
    }

    /// <summary>
    /// MC68331 queued serial module (QSM, MC68331 User's Manual section 5 and appendix D.4), $YFFC00-$YFFDFF.
    ///
    /// SCI: a Renode UART (connect an analyzer, or read <see cref="Transmitted"/>); baud = fsys / (32 x SCBR); TDRE and
    /// TC are set when a character has gone out (after one character time), RDRF when one comes in (OR when RDRF was
    /// still set); TDRE/RDRF clear by reading SCSR and then writing/reading SCDR. Interrupts TIE, TCIE, RIE.
    ///
    /// QSPI: with SPE set the queue runs from NEWQP to ENDQP: each entry sends TR[n] to the SPI device registered at
    /// the command's PCS field value (8 bits, or BITS from SPCR0 with BITSE; 9-16 bits as two bytes, most significant
    /// first) and stores the reply in RR[n]; then SPIF (interrupt with SPIFIE) and the queue stops, or wraps with WREN
    /// (to 0, or NEWQP with WRTO). One transfer takes its bits at fsys / (2 x SPBR); the delays are not modelled.
    ///
    /// Interrupts: QILR levels ILQSPI/ILSCI, vector QIVR with bit 0 = 0 for SCI and 1 for QSPI.
    /// </summary>
    public class MC68331_QSM : UARTBase, IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize,
        IMC68300InterruptSource, IPeripheralContainer<ISPIPeripheral, NumberRegistrationPoint<int>>
    {
        public MC68331_QSM(IMachine machine, MC68331_SIM sim) : base(machine)
        {
            this.sim = sim;
            this.qsmMachine = machine;
            txTimer = new LimitTimer(machine.ClockSource, 1000000, this, "sci-tx", 1, Direction.Ascending,
                enabled: false, workMode: WorkMode.OneShot, eventEnabled: true);
            txTimer.LimitReached += OnCharacterSent;
            spiTimer = new LimitTimer(machine.ClockSource, 1000000, this, "qspi", 1, Direction.Ascending,
                enabled: false, workMode: WorkMode.OneShot, eventEnabled: true);
            spiTimer.LimitReached += OnSpiTransfer;
            sim.RegisterSource(this);
            Reset();
        }

        public long Size => 0x200;

        public override Bits StopBits => Bits.One;

        public override Parity ParityBit => (sccr1 & 0x0400) == 0 ? Parity.None : (sccr1 & 0x0800) != 0 ? Parity.Odd : Parity.Even;

        public override uint BaudRate => (uint)(sim.SystemFrequency / (32 * Math.Max(1, sccr0 & 0x1FFF)));

        /// <summary>Everything the SCI sent.</summary>
        public string Transmitted => sent.ToString();

        public int Arbitration => qsmcr & 0xF;

        public int RequestLevel
        {
            get
            {
                var level = 0;
                if(SciRequest())
                {
                    level = (qilr >> 8) & 7;
                }
                if(SpiRequest())
                {
                    level = Math.Max(level, (qilr >> 11) & 7);
                }
                return level;
            }
        }

        public int Acknowledge(int level)
        {
            // the QSPI when it requests at this level and the SCI does not
            var spi = SpiRequest() && ((qilr >> 11) & 7) == level && !(SciRequest() && ((qilr >> 8) & 7) == level);
            return (qivr & 0xFE) | (spi ? 1 : 0);
        }

        public void Register(ISPIPeripheral peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            if(spiDevices.ContainsKey(registrationPoint.Address))
            {
                throw new Antmicro.Renode.Exceptions.RegistrationException("SPI device", "QSPI", "a device is already registered at this chip select value");
            }
            spiDevices[registrationPoint.Address] = peripheral;
            qsmMachine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(ISPIPeripheral peripheral)
        {
            foreach(var k in spiDevices.Where(x => x.Value == peripheral).Select(x => x.Key).ToList())
            {
                spiDevices.Remove(k);
            }
            qsmMachine.UnregisterAsAChildOf(this, peripheral);
        }

        public IEnumerable<NumberRegistrationPoint<int>> GetRegistrationPoints(ISPIPeripheral peripheral)
        {
            return spiDevices.Where(x => x.Value == peripheral).Select(x => new NumberRegistrationPoint<int>(x.Key));
        }

        IEnumerable<IRegistered<ISPIPeripheral, NumberRegistrationPoint<int>>> IPeripheralContainer<ISPIPeripheral, NumberRegistrationPoint<int>>.Children
        {
            get
            {
                return spiDevices.Select(x => Registered.Create(x.Value, new NumberRegistrationPoint<int>(x.Key)));
            }
        }

        public override void Reset()
        {
            base.Reset();
            qsmcr = 0x0080;
            qilr = 0;
            qivr = 0x0F;
            sccr0 = 0x0004;
            sccr1 = 0;
            tdre = tc = true;
            rdrf = overrun = idle = false;
            statusRead = false;
            scdrIn = 0;
            portqs = pqspar = ddrqs = 0;
            spcr0 = 0x0104;
            spcr1 = 0x0404;
            spcr2 = 0;
            spcr3 = 0;
            spsr = 0;
            Array.Clear(rr, 0, rr.Length);
            Array.Clear(tr, 0, tr.Length);
            Array.Clear(cr, 0, cr.Length);
            sent.Clear();
            txTimer.Enabled = false;
            spiTimer.Enabled = false;
            sim.Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            return (uint)ReadWord(offset) << 16 | ReadWord(offset + 2);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteWord(offset, (ushort)(value >> 16));
            WriteWord(offset + 2, (ushort)value);
        }

        public ushort ReadWord(long offset)
        {
            return Read(offset & ~1L, 0xFFFF);
        }

        public void WriteWord(long offset, ushort value)
        {
            Write(offset & ~1L, value, 0xFFFF);
        }

        public byte ReadByte(long offset)
        {
            if(offset >= 0x140 && offset < 0x150)
            {
                return cr[offset - 0x140];
            }
            var w = Read(offset & ~1L, (offset & 1) != 0 ? (ushort)0x00FF : (ushort)0xFF00);
            return (byte)((offset & 1) != 0 ? w : w >> 8);
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset >= 0x140 && offset < 0x150)
            {
                cr[offset - 0x140] = value;
                return;
            }
            if((offset & 1) != 0)
            {
                Write(offset & ~1L, value, 0x00FF);
            }
            else
            {
                Write(offset & ~1L, (ushort)(value << 8), 0xFF00);
            }
        }

        protected override void CharWritten()
        {
            // characters wait in the queue while RDRF is set (no overrun from the host side)
            if(!rdrf && TryGetCharacter(out var c))
            {
                scdrIn = c;
                rdrf = true;
            }
            sim.Update();
        }

        protected override void QueueEmptied()
        {
        }

        private ushort Read(long offset, ushort lanes)
        {
            if(offset >= 0x100 && offset < 0x120)
            {
                return rr[(offset - 0x100) / 2];
            }
            if(offset >= 0x120 && offset < 0x140)
            {
                return tr[(offset - 0x120) / 2];
            }
            if(offset >= 0x140 && offset < 0x150)
            {
                var i = (int)(offset - 0x140);
                return (ushort)(cr[i] << 8 | cr[i + 1]);
            }
            switch(offset)
            {
            case 0x00: return qsmcr;
            case 0x04: return (ushort)(qilr << 8 | qivr | 1);
            case 0x08: return sccr0;
            case 0x0A: return sccr1;
            case 0x0C:
                statusRead = true;
                return (ushort)((tdre ? 0x100 : 0) | (tc ? 0x80 : 0) | (rdrf ? 0x40 : 0) | (idle ? 0x10 : 0) | (overrun ? 0x08 : 0));
            case 0x0E:
            {
                var c = scdrIn;
                if(statusRead && (lanes & 0x00FF) != 0)
                {
                    rdrf = false;
                    overrun = false;
                    statusRead = false;
                    if(Count > 0 && TryGetCharacter(out var next))
                    {
                        scdrIn = next;
                        rdrf = true;
                    }
                    sim.Update();
                }
                return c;
            }
            case 0x14: return portqs;
            case 0x16: return (ushort)(pqspar << 8 | ddrqs);
            case 0x18: return spcr0;
            case 0x1A: return spcr1;
            case 0x1C: return spcr2;
            case 0x1E: return (ushort)(spcr3 << 8 | spsr);
            }
            return 0;
        }

        private void Write(long offset, ushort value, ushort mask)
        {
            if(offset >= 0x100 && offset < 0x120)
            {
                var i = (offset - 0x100) / 2;
                rr[i] = Merge(rr[i], value, mask);
                return;
            }
            if(offset >= 0x120 && offset < 0x140)
            {
                var i = (offset - 0x120) / 2;
                tr[i] = Merge(tr[i], value, mask);
                return;
            }
            if(offset >= 0x140 && offset < 0x150)
            {
                var i = (int)(offset - 0x140);
                if((mask & 0xFF00) != 0)
                {
                    cr[i] = (byte)(value >> 8);
                }
                if((mask & 0x00FF) != 0)
                {
                    cr[i + 1] = (byte)value;
                }
                return;
            }
            switch(offset)
            {
            case 0x00: qsmcr = (ushort)(Merge(qsmcr, value, mask) & 0xE08F); break;
            case 0x04:
            {
                var v = Merge((ushort)(qilr << 8 | qivr), value, mask);
                qilr = (byte)((v >> 8) & 0x3F);
                qivr = (byte)(v & 0xFE);
                break;
            }
            case 0x08: sccr0 = (ushort)(Merge(sccr0, value, mask) & 0x1FFF); break;
            case 0x0A: sccr1 = (ushort)(Merge(sccr1, value, mask) & 0x7FFF); break;
            case 0x0E:
                if((mask & 0x00FF) != 0)
                {
                    SendCharacter((byte)value);
                }
                break;
            case 0x14: portqs = (ushort)(Merge(portqs, value, mask) & 0xFF); break;
            case 0x16:
            {
                var v = Merge((ushort)(pqspar << 8 | ddrqs), value, mask);
                pqspar = (byte)(v >> 8);
                ddrqs = (byte)v;
                break;
            }
            case 0x18: spcr0 = Merge(spcr0, value, mask); break;
            case 0x1A:
            {
                var was = (spcr1 & SPE) != 0;
                spcr1 = Merge(spcr1, value, mask);
                if(!was && (spcr1 & SPE) != 0)
                {
                    queuePointer = spcr2 & 0xF;
                    ScheduleSpi();
                }
                else if((spcr1 & SPE) == 0)
                {
                    spiTimer.Enabled = false;
                }
                break;
            }
            case 0x1C: spcr2 = (ushort)(Merge(spcr2, value, mask) & 0xEF0F); break;
            case 0x1E:
            {
                var v = Merge((ushort)(spcr3 << 8 | spsr), value, mask);
                spcr3 = (byte)((v >> 8) & 0x07);
                // SPIF/MODF/HALTA clear when written with 0
                spsr = (byte)((spsr & ~(mask & 0xE0 & ~v)) & 0xEF);
                break;
            }
            default:
                this.Log(LogLevel.Debug, "Write to unhandled QSM register 0x{0:X}: 0x{1:X}", offset, value);
                return;
            }
            sim.Update();
        }

        private void SendCharacter(byte b)
        {
            if(statusRead)
            {
                statusRead = false;
            }
            if((sccr1 & TE) == 0)
            {
                this.Log(LogLevel.Debug, "SCI transmitter disabled: 0x{0:X2} dropped", b);
                return;
            }
            tdre = false;
            tc = false;
            TransmitCharacter(b);
            sent.Append((char)b);
            var bits = ((sccr1 & 0x0200) != 0 ? 11 : 10);
            txTimer.Enabled = false;
            txTimer.Frequency = Math.Max(1, BaudRate);
            txTimer.Value = 0;
            txTimer.Limit = (ulong)bits;
            txTimer.Enabled = true;
            sim.Update();
        }

        private void OnCharacterSent()
        {
            tdre = true;
            tc = true;
            sim.Update();
        }

        private bool SciRequest()
        {
            return (tdre && (sccr1 & TIE) != 0) || (tc && (sccr1 & TCIE) != 0) || ((rdrf || overrun) && (sccr1 & RIE) != 0);
        }

        private bool SpiRequest()
        {
            return (spsr & 0x80) != 0 && (spcr2 & 0x8000) != 0;
        }

        private void ScheduleSpi()
        {
            var bits = TransferBits(cr[queuePointer]);
            var spbr = Math.Max(2, spcr0 & 0xFF);
            var baud = (ulong)Math.Max(1, sim.SystemFrequency / (2 * spbr));
            spiTimer.Enabled = false;
            spiTimer.Frequency = baud;
            spiTimer.Value = 0;
            spiTimer.Limit = (ulong)bits;
            spiTimer.Enabled = true;
        }

        private int TransferBits(byte command)
        {
            if((command & 0x40) == 0)
            {
                return 8;
            }
            var bits = (spcr0 >> 10) & 0xF;
            return bits == 0 ? 16 : bits < 8 ? 8 : bits;
        }

        private void OnSpiTransfer()
        {
            if((spcr1 & SPE) == 0)
            {
                return;
            }
            var n = queuePointer;
            var command = cr[n];
            var bits = TransferBits(command);
            spiDevices.TryGetValue(command & 0xF, out var device);
            ushort reply;
            if(device == null)
            {
                reply = 0xFFFF;
            }
            else if(bits <= 8)
            {
                reply = device.Transmit((byte)tr[n]);
            }
            else
            {
                var hi = device.Transmit((byte)(tr[n] >> 8));
                var lo = device.Transmit((byte)tr[n]);
                reply = (ushort)(hi << 8 | lo);
            }
            rr[n] = (ushort)(reply & ((1 << bits) - 1));
            if((command & 0x80) == 0 && device != null)
            {
                device.FinishTransmission();    // CONT clear: the chip select returns to its inactive state
            }
            spsr = (byte)((spsr & 0xF0) | n);
            var end = (spcr2 >> 8) & 0xF;
            if(n == end)
            {
                spsr |= 0x80;                   // SPIF
                if((spcr2 & 0x4000) != 0)
                {
                    queuePointer = (spcr2 & 0x2000) != 0 ? spcr2 & 0xF : 0;
                    ScheduleSpi();
                }
                else
                {
                    spcr1 &= unchecked((ushort)~SPE);
                }
            }
            else
            {
                queuePointer = (n + 1) & 0xF;
                ScheduleSpi();
            }
            sim.Update();
        }

        private static ushort Merge(ushort old, ushort value, ushort mask)
        {
            return (ushort)((old & ~mask) | (value & mask));
        }

        private readonly MC68331_SIM sim;
        private readonly IMachine qsmMachine;
        private readonly LimitTimer txTimer;
        private readonly LimitTimer spiTimer;
        private readonly Dictionary<int, ISPIPeripheral> spiDevices = new Dictionary<int, ISPIPeripheral>();
        private readonly StringBuilder sent = new StringBuilder();
        private readonly ushort[] rr = new ushort[16];
        private readonly ushort[] tr = new ushort[16];
        private readonly byte[] cr = new byte[17];
        private ushort qsmcr, sccr0, sccr1, portqs, spcr0, spcr1, spcr2;
        private byte qilr, qivr, pqspar, ddrqs, spcr3, spsr, scdrIn;
        private bool tdre, tc, rdrf, overrun, idle, statusRead;
        private int queuePointer;

        private const ushort TIE = 0x0080;
        private const ushort TCIE = 0x0040;
        private const ushort RIE = 0x0020;
        private const ushort TE = 0x0008;
        private const ushort SPE = 0x8000;
    }
}
