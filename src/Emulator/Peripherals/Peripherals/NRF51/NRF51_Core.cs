//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.NRF51
{
    /// <summary>
    /// Base of the nRF51 peripherals (Reference Manual v3.0, 10.1): tasks at 0x000-0x0FC (write 1 to trigger),
    /// events at 0x100-0x1FC (set by the peripheral, cleared by writing 0), SHORTS at 0x200, INTEN/INTENSET/INTENCLR
    /// at 0x300/0x304/0x308 (bit n enables the interrupt of event n). Every event is also offered to the PPI.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public abstract class NRF51_Peripheral : IDoubleWordPeripheral, IKnownSize, IGPIOSender
    {
        protected NRF51_Peripheral(IMachine machine)
        {
            this.machine = machine;
            IRQ = new GPIO();
        }

        public virtual long Size => 0x1000;
        public GPIO IRQ { get; }

        public virtual void Reset()
        {
            Array.Clear(events, 0, events.Length);
            inten = 0;
            shorts = 0;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0x100)
            {
                return 0;
            }
            if(offset < 0x200)
            {
                return events[(offset - 0x100) / 4];
            }
            switch(offset)
            {
            case 0x200: return shorts;
            case 0x300: case 0x304: case 0x308: return inten;
            default: return Read(offset);
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0x100)
            {
                if((value & 1) != 0)
                {
                    Task((int)(offset / 4));
                }
                return;
            }
            if(offset < 0x200)
            {
                events[(offset - 0x100) / 4] = value & 1;
                Update();
                return;
            }
            switch(offset)
            {
            case 0x200: shorts = value; break;
            case 0x300: inten = value; Update(); InterruptEnableChanged(); break;
            case 0x304: inten |= value; Update(); InterruptEnableChanged(); break;
            case 0x308: inten &= ~value; Update(); InterruptEnableChanged(); break;
            default: Write(offset, value); break;
            }
        }

        /// <summary>The block's address as software sees it, when the model sits at an alias (shared SPI/TWI instances).</summary>
        public ulong? PpiBase { get; set; }

        /// <summary>Address of the block (for the PPI's event and task addresses).</summary>
        public ulong BaseAddress
        {
            get
            {
                if(PpiBase.HasValue)
                {
                    return PpiBase.Value;
                }
                if(baseAddress == null)
                {
                    var r = machine.SystemBus.GetRegistrationPoints(this).OfType<BusRangeRegistration>().FirstOrDefault();
                    baseAddress = r?.Range.StartAddress ?? 0;
                }
                return baseAddress.Value;
            }
        }

        protected abstract uint Read(long offset);
        protected abstract void Write(long offset, uint value);
        protected abstract void Task(int index);
        /// <summary>INTEN changed (blocks whose events exist only while enabled, such as the RTC, reschedule).</summary>
        protected virtual void InterruptEnableChanged() { }

        /// <summary>Generates event <paramref name="index"/> (offset 0x100 + 4 index): register, interrupt, PPI.</summary>
        protected void Event(int index, bool route = true)
        {
            events[index] = 1;
            Update();
            if(route)
            {
                Ppi?.OnEvent(BaseAddress + 0x100 + (ulong)(4 * index));
            }
        }

        protected bool Short(int bit) => (shorts & (1u << bit)) != 0;
        protected uint InterruptEnable => inten;

        protected virtual void Update()
        {
            var any = false;
            for(var i = 0; i < 32; i++)
            {
                if(events[i] != 0 && (inten & (1u << i)) != 0)
                {
                    any = true;
                    break;
                }
            }
            IRQ.Set(any);
        }

        protected NRF51_PPI Ppi
        {
            get
            {
                if(ppi == null && !ppiSearched)
                {
                    ppi = machine.GetPeripheralsOfType<NRF51_PPI>().FirstOrDefault();
                    ppiSearched = true;
                }
                return ppi;
            }
        }

        protected readonly IMachine machine;
        protected readonly uint[] events = new uint[64];
        private uint inten, shorts;
        private ulong? baseAddress;
        private NRF51_PPI ppi;
        private bool ppiSearched;
    }

    /// <summary>
    /// PPI (Reference Manual 11): 16 programmable channels (EEP/TEP), CHEN/CHENSET/CHENCLR, 4 groups with
    /// CHG[n].EN/DIS tasks, and the preprogrammed channels 20-31 (TIMER0, RTC0, RADIO, CCM, AAR). An event at a
    /// channel's EEP writes 1 to its TEP.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class NRF51_PPI : IDoubleWordPeripheral, IKnownSize
    {
        public NRF51_PPI(IMachine machine)
        {
            this.machine = machine;
            Reset();
        }

        public long Size => 0x1000;

        public void Reset()
        {
            chen = 0;
            Array.Clear(eep, 0, eep.Length);
            Array.Clear(tep, 0, tep.Length);
            Array.Clear(chg, 0, chg.Length);
            // preprogrammed channels 20-31
            uint t0 = 0x40008000, rtc0 = 0x4000B000, radio = 0x40001000, ccm = 0x4000F000, aar = 0x4000F000;
            Fixed(20, t0 + 0x140, radio + 0x000);       // TIMER0 COMPARE[0] -> RADIO TXEN
            Fixed(21, t0 + 0x140, radio + 0x004);       // -> RADIO RXEN
            Fixed(22, t0 + 0x144, radio + 0x010);       // TIMER0 COMPARE[1] -> RADIO DISABLE
            Fixed(23, radio + 0x128, aar + 0x000);      // RADIO BCMATCH -> AAR START
            Fixed(24, radio + 0x100, ccm + 0x000);      // RADIO READY -> CCM KSGEN
            Fixed(25, radio + 0x104, ccm + 0x004);      // RADIO ADDRESS -> CCM CRYPT
            Fixed(26, radio + 0x104, t0 + 0x044);       // RADIO ADDRESS -> TIMER0 CAPTURE[1]
            Fixed(27, radio + 0x10C, t0 + 0x048);       // RADIO END -> TIMER0 CAPTURE[2]
            Fixed(28, rtc0 + 0x140, radio + 0x000);     // RTC0 COMPARE[0] -> RADIO TXEN
            Fixed(29, rtc0 + 0x140, radio + 0x004);     // -> RADIO RXEN
            Fixed(30, rtc0 + 0x140, t0 + 0x00C);        // RTC0 COMPARE[0] -> TIMER0 CLEAR
            Fixed(31, rtc0 + 0x140, t0 + 0x000);        // -> TIMER0 START
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x510 && offset < 0x590)
            {
                var n = (int)(offset - 0x510) / 8;
                return (offset & 4) == 0 ? eep[n] : tep[n];
            }
            if(offset >= 0x800 && offset < 0x810)
            {
                return chg[(offset - 0x800) / 4];
            }
            switch(offset)
            {
            case 0x500: case 0x504: case 0x508: return chen;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0x20)
            {
                if((value & 1) != 0)
                {
                    var g = (int)(offset / 8);
                    if((offset & 4) == 0)
                    {
                        chen |= chg[g];
                    }
                    else
                    {
                        chen &= ~chg[g];
                    }
                }
                return;
            }
            if(offset >= 0x510 && offset < 0x590)
            {
                var n = (int)(offset - 0x510) / 8;
                if((offset & 4) == 0)
                {
                    eep[n] = value;
                }
                else
                {
                    tep[n] = value;
                }
                return;
            }
            if(offset >= 0x800 && offset < 0x810)
            {
                chg[(offset - 0x800) / 4] = value;
                return;
            }
            switch(offset)
            {
            case 0x500: chen = value; break;
            case 0x504: chen |= value; break;
            case 0x508: chen &= ~value; break;
            }
        }

        /// <summary>An event happened at <paramref name="address"/>: trigger the tasks of the channels listening to it.</summary>
        public void OnEvent(ulong address)
        {
            if(depth > 8)
            {
                return;                                         // a loop of channels: stop
            }
            depth++;
            try
            {
                for(var n = 0; n < 32; n++)
                {
                    if((chen & (1u << n)) != 0 && eep[n] == address && tep[n] != 0)
                    {
                        machine.SystemBus.WriteDoubleWord(tep[n], 1);
                    }
                }
            }
            finally
            {
                depth--;
            }
        }

        private void Fixed(int n, uint e, uint t)
        {
            eep[n] = e;
            tep[n] = t;
        }

        private readonly IMachine machine;
        private readonly uint[] eep = new uint[32], tep = new uint[32], chg = new uint[4];
        private uint chen;
        private int depth;
    }

    /// <summary>
    /// POWER and CLOCK (Reference Manual 12, 13) sharing 0x40000000. CLOCK: HFCLKSTART/STOP, LFCLKSTART/STOP, CAL,
    /// CTSTART/STOP tasks; HFCLKSTARTED, LFCLKSTARTED, DONE, CTTO events; HFCLKRUN/STAT, LFCLKRUN/STAT,
    /// LFCLKSRC(COPY), CTIV, XTALFREQ. POWER: CONSTLAT/LOWPWR tasks, POFWARN event, RESETREAS (write 1 to clear),
    /// RAMSTATUS, SYSTEMOFF (halts the CPU until a GPIO DETECT wakes the chip with a reset, RESETREAS.OFF set and RAM
    /// kept), POFCON, GPREGRET (kept over resets), RAMON/RAMONB, RESET, DCDCEN. Oscillators start at once. A software
    /// reset (SYSRESETREQ, input 0) or a watchdog reset restarts the chip keeping flash and RAM.
    /// </summary>
    public class NRF51_PowerClock : NRF51_Peripheral, IGPIOReceiver
    {
        public NRF51_PowerClock(IMachine machine) : base(machine)
        {
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            hfRun = lfRun = false;
            hfStat = 0;
            lfStat = 0;
            lfSrc = 0;
            ctiv = 0;
            if(!keep)
            {
                resetReas = 0;
                gpregret = 0;
            }
            keep = false;
            pofcon = 0;
            ramon = 0x3;
            ramonb = 0x3;
            dcdc = 0;
            xtal = 0xFF;
            off = false;
        }

        /// <summary>Input 0: the NVIC's SYSRESETREQ (connect `nvic SystemResetRequest -> power@0`): a chip reset that keeps
        /// flash and RAM, with RESETREAS.SREQ.</summary>
        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && value)
            {
                ChipReset(1u << 2);
            }
        }

        /// <summary>Chip in System OFF (waiting for a DETECT wake-up).</summary>
        public bool SystemOff => off;

        /// <summary>A reset of the whole chip keeping RAM, with the given RESETREAS bits (watchdog, wake-up).</summary>
        public void ChipReset(uint reason, bool clearRam = false)
        {
            machine.LocalTimeSource.ExecuteInNearestSyncedState(_ =>
            {
                var gp = gpregret;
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
                resetReas |= reason;
                gpregret = gp;
                foreach(var c in machine.SystemBus.GetCPUs().OfType<TranslationCPU>())
                {
                    c.Reset();
                    c.IsHalted = false;
                    c.Resume();
                }
            });
        }

        /// <summary>A DETECT signal from the GPIO: leaves System OFF.</summary>
        public void Detect()
        {
            if(off)
            {
                this.Log(LogLevel.Info, "Wake-up from System OFF");
                ChipReset(1u << 16);
            }
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x400: return resetReas;
            case 0x408: return hfRun ? 1u : 0;
            case 0x40C: return hfStat;
            case 0x414: return lfRun ? 1u : 0;
            case 0x418: return lfStat;
            case 0x41C: return lfStat & 3;
            case 0x428: return ramon & 0xF | (ramonb & 0x3) << 2;
            case 0x510: return pofcon;
            case 0x518: return lfSrc;
            case 0x51C: return gpregret;
            case 0x524: return ramon;
            case 0x538: return ctiv;
            case 0x550: return xtal;
            case 0x554: return ramonb;
            case 0x578: return dcdc;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x400: resetReas &= ~value; break;
            case 0x500:
                if((value & 1) != 0)
                {
                    this.Log(LogLevel.Info, "System OFF");
                    off = true;
                    foreach(var c in machine.SystemBus.GetCPUs())
                    {
                        c.IsHalted = true;
                    }
                }
                break;
            case 0x510: pofcon = value & 0x7; break;
            case 0x518: lfSrc = value & 3; break;
            case 0x51C: gpregret = value & 0xFF; break;
            case 0x524: ramon = value; break;
            case 0x538: ctiv = value & 0x7F; break;
            case 0x544: break;
            case 0x550: xtal = value & 0xFF; break;
            case 0x554: ramonb = value; break;
            case 0x578: dcdc = value & 1; break;
            }
        }

        protected override void Task(int index)
        {
            switch(index)
            {
            case 0:                                     // HFCLKSTART: the crystal
                hfRun = true;
                hfStat = 0x10001;
                Event(0);
                break;
            case 1:
                hfRun = false;
                hfStat = 0;
                break;
            case 2:                                     // LFCLKSTART
                lfRun = true;
                lfStat = 0x10000 | (lfSrc & 3);
                Event(1);
                break;
            case 3:
                lfRun = false;
                lfStat = 0;
                break;
            case 4:                                     // CAL
                Event(3);
                break;
            case 5:                                     // CTSTART: calibration timer (expires at once)
                Event(4);
                break;
            }
        }

        private bool hfRun, lfRun, off, keep;
        private uint hfStat, lfStat, lfSrc, ctiv, resetReas, gpregret, pofcon, ramon, ramonb, dcdc, xtal;
    }

    /// <summary>
    /// GPIO (Reference Manual 14) at 0x50000000: OUT/OUTSET/OUTCLR, IN, DIR/DIRSET/DIRCLR, PIN_CNF[0-31] (DIR, INPUT
    /// disconnect, PULL, SENSE). Pins 0-31 are GPIO outputs/inputs (`gpio0 OnGPIO 17 true`); an undriven pin reads its
    /// pull (none: its last level). GPIOTE can take a pin over (task mode). The DETECT signal (any pin whose SENSE
    /// level is met) goes to GPIOTE (PORT event) and wakes the chip from System OFF. Helpers: RecordPin/PinEdges/
    /// PinLevel, Wire (a jumper between two pins).
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class NRF51_GPIO : IDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput, IGPIOReceiver,
        IRegisterablePeripheral<IGPIOReceiver, NumberRegistrationPoint<int>>, IRegisterablePeripheral<IGPIOReceiver, NullRegistrationPoint>
    {
        public NRF51_GPIO(IMachine machine)
        {
            this.machine = machine;
            var d = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 32; i++)
            {
                d[i] = new GPIO();
            }
            Connections = d;
            clock = new LimitTimer(machine.ClockSource, 1000000000, this, "ns", limit: ulong.MaxValue, direction: Direction.Ascending,
                enabled: true, eventEnabled: false);
            Reset();
        }

        public long Size => 0x800;
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public event Action<int, bool> InputChanged;
        /// <summary>Raised when DETECT rises.</summary>
        public event Action Detect;
        public double Now => clock.Value / 1e9;

        public void Register(IGPIOReceiver peripheral, NumberRegistrationPoint<int> registrationPoint) => machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        public void Register(IGPIOReceiver peripheral, NullRegistrationPoint registrationPoint) => machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        public void Unregister(IGPIOReceiver peripheral) => machine.UnregisterAsAChildOf(this, peripheral);

        public void Reset()
        {
            outReg = dir = 0;
            for(var i = 0; i < 32; i++)
            {
                cnf[i] = 2;                                     // input disconnected
            }
            overrideMask = overrideLevel = 0;
            Update();
        }

        public uint Inputs => inputs;
        public uint Levels => levels;

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= 32)
            {
                return;
            }
            extDriven |= 1u << number;
            ext = value ? ext | (1u << number) : ext & ~(1u << number);
            Update();
        }

        public void Release(int pin)
        {
            extDriven &= ~(1u << pin);
            Update();
        }

        /// <summary>GPIOTE task mode: the pin is driven by GPIOTE with <paramref name="level"/> (or released).</summary>
        public void SetOverride(int pin, bool owned, bool level)
        {
            var b = 1u << pin;
            overrideMask = owned ? overrideMask | b : overrideMask & ~b;
            overrideLevel = level ? overrideLevel | b : overrideLevel & ~b;
            Update();
        }

        public void Wire(int from, int to)
        {
            wires.RemoveAll(w => w.Item2 == to);
            wires.Add(Tuple.Create(from, to));
            Update();
        }

        public void RecordPin(int pin) => recorded[pin] = new List<double>();

        public string PinEdges(int pin) => recorded.TryGetValue(pin, out var l)
            ? string.Join(" ", l.Select(t => t.ToString("0.000000", System.Globalization.CultureInfo.InvariantCulture))) : "";

        public int PinLevel(int pin) => (int)((levels >> pin) & 1);

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x504: case 0x508: case 0x50C: return outReg;
            case 0x510: return inputs;
            case 0x514: case 0x518: case 0x51C: return dir;
            default:
                if(offset >= 0x700 && offset < 0x780)
                {
                    return cnf[(offset - 0x700) / 4];
                }
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x504: outReg = value; break;
            case 0x508: outReg |= value; break;
            case 0x50C: outReg &= ~value; break;
            case 0x514: SetDir(value); break;
            case 0x518: SetDir(dir | value); break;
            case 0x51C: SetDir(dir & ~value); break;
            default:
                if(offset >= 0x700 && offset < 0x780)
                {
                    var n = (int)(offset - 0x700) / 4;
                    cnf[n] = value & 0x3070F;
                    dir = (cnf[n] & 1) != 0 ? dir | (1u << n) : dir & ~(1u << n);
                }
                break;
            }
            Update();
        }

        private void SetDir(uint v)
        {
            dir = v;
            for(var i = 0; i < 32; i++)
            {
                cnf[i] = (dir & (1u << i)) != 0 ? cnf[i] | 1 : cnf[i] & ~1u;
            }
        }

        private void Update()
        {
            for(var pass = 0; pass < 4; pass++)
            {
                UpdateOnce();
                var changed = false;
                foreach(var w in wires)
                {
                    var b = 1u << w.Item2;
                    if((drivenMask & (1u << w.Item1)) == 0)
                    {
                        if((extDriven & b) != 0)
                        {
                            extDriven &= ~b;
                            changed = true;
                        }
                        continue;
                    }
                    var l = (levels & (1u << w.Item1)) != 0;
                    if((extDriven & b) == 0 || ((ext & b) != 0) != l)
                    {
                        extDriven |= b;
                        ext = l ? ext | b : ext & ~b;
                        changed = true;
                    }
                }
                if(!changed)
                {
                    break;
                }
            }
        }

        private void UpdateOnce()
        {
            uint lv = 0, driven = 0;
            for(var i = 0; i < 32; i++)
            {
                var b = 1u << i;
                bool l;
                if((overrideMask & b) != 0)
                {
                    l = (overrideLevel & b) != 0;
                    driven |= b;
                }
                else if((dir & b) != 0)
                {
                    l = (outReg & b) != 0;
                    driven |= b;
                }
                else if((extDriven & b) != 0)
                {
                    l = (ext & b) != 0;
                }
                else
                {
                    var pull = (cnf[i] >> 2) & 3;
                    l = pull == 3 || (pull == 0 && (levels & b) != 0);
                }
                if(l)
                {
                    lv |= b;
                }
            }
            drivenMask = driven;
            uint inp = 0;
            for(var i = 0; i < 32; i++)
            {
                if((cnf[i] & 2) == 0 && (lv & (1u << i)) != 0)
                {
                    inp |= 1u << i;
                }
            }
            var oldLevels = levels;
            var oldInputs = inputs;
            levels = lv;
            inputs = inp;
            for(var i = 0; i < 32; i++)
            {
                var b = 1u << i;
                if(((oldLevels ^ lv) & b) != 0)
                {
                    Connections[i].Set((lv & b) != 0);
                    if(recorded.TryGetValue(i, out var rec))
                    {
                        rec.Add(Now);
                    }
                }
            }
            var ch = oldInputs ^ inp;
            if(ch != 0 && InputChanged != null)
            {
                for(var i = 0; i < 32; i++)
                {
                    if((ch & (1u << i)) != 0)
                    {
                        InputChanged(i, (inp & (1u << i)) != 0);
                    }
                }
            }
            // DETECT: any pin with SENSE whose level (on the pad, input connected) matches
            var det = false;
            for(var i = 0; i < 32; i++)
            {
                var sense = (cnf[i] >> 16) & 3;
                var l = (lv & (1u << i)) != 0;
                if((sense == 2 && l) || (sense == 3 && !l))
                {
                    det = true;
                }
            }
            if(det && !detect)
            {
                detect = true;
                Detect?.Invoke();
            }
            detect = det;
        }

        private readonly IMachine machine;
        private readonly LimitTimer clock;
        private readonly uint[] cnf = new uint[32];
        private uint outReg, dir, inputs, levels, ext, extDriven, overrideMask, overrideLevel, drivenMask;
        private bool detect;
        private readonly List<Tuple<int, int>> wires = new List<Tuple<int, int>>();
        private readonly Dictionary<int, List<double>> recorded = new Dictionary<int, List<double>>();
    }

    /// <summary>
    /// GPIOTE (Reference Manual 15): 4 channels, CONFIG[n] (MODE event/task, PSEL, POLARITY, OUTINIT), OUT[n] tasks
    /// (set/clear/toggle the pin it owns), IN[n] events on pin edges, PORT event on DETECT rising.
    /// </summary>
    public class NRF51_GPIOTE : NRF51_Peripheral
    {
        public NRF51_GPIOTE(IMachine machine, NRF51_GPIO gpio, NRF51_PowerClock power = null) : base(machine)
        {
            this.gpio = gpio;
            gpio.InputChanged += OnPin;
            gpio.Detect += () =>
            {
                Event(31);
                power?.Detect();
            };
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            for(var i = 0; i < 4; i++)
            {
                if((config[i] & 3) == 3)
                {
                    gpio?.SetOverride((int)((config[i] >> 8) & 0x1F), false, false);
                }
                config[i] = 0;
            }
        }

        protected override uint Read(long offset) => offset >= 0x510 && offset < 0x520 ? config[(offset - 0x510) / 4] : 0;

        protected override void Write(long offset, uint value)
        {
            if(offset < 0x510 || offset >= 0x520)
            {
                return;
            }
            var n = (int)(offset - 0x510) / 4;
            var old = config[n];
            if((old & 3) == 3)
            {
                gpio.SetOverride((int)((old >> 8) & 0x1F), false, false);
            }
            config[n] = value & 0x00131F03;               // MODE, PSEL, POLARITY, OUTINIT
            if((config[n] & 3) == 3)
            {
                level[n] = (config[n] & (1u << 20)) != 0;
                gpio.SetOverride(Pin(n), true, level[n]);
            }
        }

        protected override void Task(int index)
        {
            if(index >= 4 || (config[index] & 3) != 3)
            {
                return;
            }
            switch((config[index] >> 16) & 3)
            {
            case 1: level[index] = true; break;
            case 2: level[index] = false; break;
            case 3: level[index] = !level[index]; break;
            }
            gpio.SetOverride(Pin(index), true, level[index]);
        }

        private int Pin(int n) => (int)((config[n] >> 8) & 0x1F);

        private void OnPin(int pin, bool l)
        {
            for(var n = 0; n < 4; n++)
            {
                if((config[n] & 3) != 1 || Pin(n) != pin)
                {
                    continue;
                }
                var pol = (config[n] >> 16) & 3;
                if((pol == 1 && l) || (pol == 2 && !l) || pol == 3)
                {
                    Event(n);
                }
            }
        }

        private readonly NRF51_GPIO gpio;
        private readonly uint[] config = new uint[4];
        private readonly bool[] level = new bool[4];
    }

    /// <summary>
    /// TIMER (Reference Manual 18): START, STOP, COUNT, CLEAR, SHUTDOWN, CAPTURE[0-3] tasks; COMPARE[0-3] events;
    /// SHORTS COMPARE[n]_CLEAR (bit n) and COMPARE[n]_STOP (bit 8 + n); MODE (timer/counter), BITMODE (16, 8, 24, 32
    /// bits; TIMER1/2 limited to 16 by <c>maxBits</c>), PRESCALER (16 MHz / 2^n), CC[0-3].
    /// </summary>
    public class NRF51_Timer : NRF51_Peripheral
    {
        public NRF51_Timer(IMachine machine, int maxBits = 32) : base(machine)
        {
            this.maxBits = maxBits;
            counter = new LimitTimer(machine.ClockSource, 16000000, this, "count", limit: ulong.MaxValue, direction: Direction.Ascending,
                eventEnabled: false);
            compare = new LimitTimer(machine.ClockSource, 16000000, this, "cmp", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            compare.LimitReached += OnCompare;
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            counter.Enabled = false;
            compare.Enabled = false;
            running = false;
            mode = 0;
            bitmode = 0;
            prescaler = 4;
            baseCount = 0;
            Array.Clear(cc, 0, cc.Length);
        }

        private int Bits
        {
            get
            {
                int b;
                switch(bitmode)
                {
                case 1: b = 8; break;
                case 2: b = 24; break;
                case 3: b = 32; break;
                default: b = 16; break;
                }
                return Math.Min(b, maxBits);
            }
        }

        private ulong Mask => Bits >= 32 ? 0xFFFFFFFF : (1UL << Bits) - 1;

        private uint Count => (uint)((baseCount + (running && mode == 0 ? counter.Value : 0)) & Mask);

        protected override uint Read(long offset)
        {
            if(offset >= 0x540 && offset < 0x550)
            {
                return cc[(offset - 0x540) / 4];
            }
            switch(offset)
            {
            case 0x504: return mode;
            case 0x508: return bitmode;
            case 0x510: return prescaler;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            if(offset >= 0x540 && offset < 0x550)
            {
                cc[(offset - 0x540) / 4] = (uint)(value & Mask);
                Reschedule();
                return;
            }
            switch(offset)
            {
            case 0x504: mode = value & 1; break;
            case 0x508: Freeze(); bitmode = value & 3; Reschedule(); break;
            case 0x510: Freeze(); prescaler = Math.Min(9u, value & 0xF); Reschedule(); break;
            }
        }

        protected override void Task(int index)
        {
            switch(index)
            {
            case 0:                                     // START
                if(!running)
                {
                    running = true;
                    counter.Frequency = (ulong)(16000000 >> (int)prescaler);
                    counter.Value = 0;
                    counter.Enabled = mode == 0;
                    Reschedule();
                }
                break;
            case 1:                                     // STOP
            case 4:                                     // SHUTDOWN
                Freeze();
                running = false;
                counter.Enabled = false;
                compare.Enabled = false;
                break;
            case 2:                                     // COUNT
                if(running && mode == 1)
                {
                    baseCount = (baseCount + 1) & Mask;
                    for(var n = 0; n < 4; n++)
                    {
                        if(cc[n] == baseCount)
                        {
                            Hit(n);
                        }
                    }
                }
                break;
            case 3:                                     // CLEAR
                baseCount = 0;
                counter.Value = 0;
                Reschedule();
                break;
            default:
                if(index >= 16 && index < 20)
                {
                    cc[index - 16] = Count;             // CAPTURE[n]
                    Reschedule();
                }
                break;
            }
        }

        private void Freeze()
        {
            baseCount = Count;
            counter.Value = 0;
        }

        private void Reschedule()
        {
            compare.Enabled = false;
            if(!running || mode != 0)
            {
                return;
            }
            var now = Count;
            ulong best = ulong.MaxValue;
            for(var n = 0; n < 4; n++)
            {
                var d = (cc[n] - (ulong)now) & Mask;
                if(d == 0)
                {
                    d = Mask + 1;
                }
                best = Math.Min(best, d);
            }
            compare.Frequency = counter.Frequency;
            compare.Value = 0;
            compare.Limit = best;
            compare.Enabled = true;
        }

        private void OnCompare()
        {
            var now = Count;
            var clear = false;
            var stop = false;
            for(var n = 0; n < 4; n++)
            {
                if(cc[n] == now)
                {
                    clear |= Short(n);
                    stop |= Short(8 + n);
                }
            }
            if(clear)
            {
                baseCount = 0;
                counter.Value = 0;
            }
            if(stop)
            {
                Freeze();
                running = false;
                counter.Enabled = false;
            }
            for(var n = 0; n < 4; n++)
            {
                if(cc[n] == now)
                {
                    Event(16 + n);
                }
            }
            Reschedule();
        }

        private void Hit(int n)
        {
            if(Short(n))
            {
                baseCount = 0;
            }
            if(Short(8 + n))
            {
                running = false;
            }
            Event(16 + n);
        }

        private readonly int maxBits;
        private readonly LimitTimer counter, compare;
        private readonly uint[] cc = new uint[4];
        private uint mode, bitmode, prescaler;
        private ulong baseCount;
        private bool running;
    }

    /// <summary>
    /// RTC (Reference Manual 19): START, STOP, CLEAR, TRIGOVRFLW tasks; TICK, OVRFLW, COMPARE[0-3] events, each
    /// generated only when enabled in INTEN or EVTEN (EVTEN also routes it to the PPI); 24-bit COUNTER at
    /// 32768 / (PRESCALER + 1); CC[0-3] (RTC0 has 3).
    /// </summary>
    public class NRF51_RTC : NRF51_Peripheral
    {
        public NRF51_RTC(IMachine machine, int numberOfCompares = 4) : base(machine)
        {
            compares = numberOfCompares;
            counter = new LimitTimer(machine.ClockSource, 32768, this, "count", limit: ulong.MaxValue, direction: Direction.Ascending,
                eventEnabled: false);
            next = new LimitTimer(machine.ClockSource, 32768, this, "next", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            next.LimitReached += OnNext;
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            counter.Enabled = false;
            next.Enabled = false;
            running = false;
            prescaler = 0;
            baseCount = 0;
            evten = 0;
            Array.Clear(cc, 0, cc.Length);
        }

        private uint Count => (uint)((baseCount + (running ? counter.Value : 0)) & 0xFFFFFF);

        protected override uint Read(long offset)
        {
            if(offset >= 0x540 && offset < 0x550)
            {
                return cc[(offset - 0x540) / 4];
            }
            switch(offset)
            {
            case 0x340: case 0x344: case 0x348: return evten;
            case 0x504: return Count;
            case 0x508: return prescaler;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            if(offset >= 0x540 && offset < 0x550)
            {
                cc[(offset - 0x540) / 4] = value & 0xFFFFFF;
                Reschedule();
                return;
            }
            switch(offset)
            {
            case 0x340: evten = value; Reschedule(); break;
            case 0x344: evten |= value; Reschedule(); break;
            case 0x348: evten &= ~value; Reschedule(); break;
            case 0x508:
                if(!running)
                {
                    prescaler = value & 0xFFF;
                }
                break;
            }
        }

        protected override void InterruptEnableChanged()
        {
            Reschedule();
        }

        protected override void Task(int index)
        {
            switch(index)
            {
            case 0:
                if(!running)
                {
                    running = true;
                    counter.Frequency = 32768;
                    counter.Divider = prescaler + 1UL;
                    counter.Value = 0;
                    counter.Enabled = true;
                    Reschedule();
                }
                break;
            case 1:
                baseCount = Count;
                running = false;
                counter.Enabled = false;
                next.Enabled = false;
                break;
            case 2:
                baseCount = 0;
                counter.Value = 0;
                Reschedule();
                break;
            case 3:
                baseCount = 0xFFFFF0;
                counter.Value = 0;
                Reschedule();
                break;
            }
        }

        private bool Enabled(int bit) => ((InterruptEnable | evten) & (1u << bit)) != 0;

        private void Reschedule()
        {
            next.Enabled = false;
            if(!running)
            {
                return;
            }
            var now = Count;
            ulong best = Enabled(0) ? 1 : (0x1000000UL - now);     // TICK, else the overflow
            for(var n = 0; n < compares; n++)
            {
                if(Enabled(16 + n))
                {
                    var d = (cc[n] - (ulong)now) & 0xFFFFFF;
                    if(d == 0)
                    {
                        d = 0x1000000;
                    }
                    best = Math.Min(best, d);
                }
            }
            next.Frequency = 32768;
            next.Divider = prescaler + 1UL;
            next.Value = 0;
            next.Limit = Math.Max(1, best);
            next.Enabled = true;
        }

        private void OnNext()
        {
            var now = Count;
            if(Enabled(0))
            {
                Fire(0);
            }
            if(now == 0 && Enabled(1))
            {
                Fire(1);
            }
            for(var n = 0; n < compares; n++)
            {
                if(cc[n] == now && Enabled(16 + n))
                {
                    Fire(16 + n);
                }
            }
            Reschedule();
        }

        private void Fire(int bit)
        {
            Event(bit, (evten & (1u << bit)) != 0);
        }

        private readonly int compares;
        private readonly LimitTimer counter, next;
        private readonly uint[] cc = new uint[4];
        private uint prescaler, evten;
        private ulong baseCount;
        private bool running;
    }
}
