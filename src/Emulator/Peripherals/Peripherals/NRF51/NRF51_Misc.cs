//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.NRF51
{
    /// <summary>
    /// ADC (Reference Manual 31): START, STOP tasks; END event; BUSY, ENABLE, CONFIG (RES 8/9/10 bits, INPSEL
    /// analog input or VDD with 1/1, 2/3, 1/3 prescaling, REFSEL VBG 1.2 V / external / VDD 1/2 / VDD 1/3, PSEL,
    /// EXTREFSEL), RESULT. A conversion takes 20 us (8 bit) to 68 us (10 bit). Inputs AIN0-7 (P0.26, P0.27, P0.01-
    /// P0.06) are set with <see cref="SetVoltage"/>; <see cref="Vdd"/> is the supply, AREF0/1 the external references.
    /// </summary>
    public class NRF51_ADC : NRF51_Peripheral
    {
        public NRF51_ADC(IMachine machine) : base(machine)
        {
            conv = new LimitTimer(machine.ClockSource, 1000000, this, "conv", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            conv.LimitReached += Done;
            Vdd = 3.0;
            ExtRef0 = ExtRef1 = 1.2;
            Reset();
        }

        public double Vdd { get; set; }
        public double ExtRef0 { get; set; }
        public double ExtRef1 { get; set; }

        public void SetVoltage(int ain, double volts)
        {
            if(ain >= 0 && ain < 8)
            {
                voltage[ain] = volts;
                VoltageChanged?.Invoke();
            }
        }

        public double GetVoltage(int ain) => ain >= 0 && ain < 8 ? voltage[ain] : 0;

        public event Action VoltageChanged;

        public override void Reset()
        {
            base.Reset();
            conv.Enabled = false;
            enable = 0;
            config = 0x18;
            result = 0;
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x400: return conv.Enabled ? 1u : 0;
            case 0x500: return enable;
            case 0x504: return config;
            case 0x508: return result;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x500: enable = value & 3; break;
            case 0x504: config = value & 0x3FF7F; break;
            }
        }

        protected override void Task(int index)
        {
            if(index == 0 && enable != 0)
            {
                var res = config & 3;
                conv.Value = 0;
                conv.Limit = res == 0 ? 20UL : res == 1 ? 36UL : 68UL;
                conv.Enabled = true;
            }
            else if(index == 1)
            {
                conv.Enabled = false;
            }
        }

        private void Done()
        {
            var res = config & 3;
            var bits = res == 0 ? 8 : res == 1 ? 9 : 10;
            var inpsel = (config >> 2) & 7;
            var refsel = (config >> 5) & 3;
            double input;
            var psel = (config >> 8) & 0xFF;
            var ain = 0;
            for(var i = 0; i < 8; i++)
            {
                if((psel & (1u << i)) != 0)
                {
                    ain = i;
                    break;
                }
            }
            switch(inpsel)
            {
            case 0: input = voltage[ain]; break;
            case 1: input = voltage[ain] * 2 / 3; break;
            case 2: input = voltage[ain] / 3; break;
            case 5: input = Vdd * 2 / 3; break;
            case 6: input = Vdd / 3; break;
            default: input = 0; break;
            }
            double vref;
            switch(refsel)
            {
            case 1: vref = ((config >> 16) & 3) == 2 ? ExtRef1 : ExtRef0; break;
            case 2: vref = Vdd / 2; break;
            case 3: vref = Vdd / 3; break;
            default: vref = 1.2; break;
            }
            var max = (1 << bits) - 1;
            result = (uint)Math.Max(0, Math.Min(max, Math.Round(input / vref * max)));
            Event(0);
        }

        private readonly LimitTimer conv;
        private readonly double[] voltage = new double[8];
        private uint enable, config, result;
    }

    /// <summary>TEMP (Reference Manual 32): START, STOP; DATARDY 36 us later; TEMP in 0.25 C steps from <see cref="Temperature"/>.</summary>
    public class NRF51_TEMP : NRF51_Peripheral
    {
        public NRF51_TEMP(IMachine machine) : base(machine)
        {
            conv = new LimitTimer(machine.ClockSource, 1000000, this, "conv", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            conv.LimitReached += () =>
            {
                temp = (uint)(int)Math.Round(Temperature * 4);
                Event(0);
            };
            Temperature = 25;
            Reset();
        }

        public double Temperature { get; set; }

        public override void Reset()
        {
            base.Reset();
            conv.Enabled = false;
            temp = 0;
        }

        protected override uint Read(long offset) => offset == 0x508 ? temp : 0;

        protected override void Write(long offset, uint value)
        {
        }

        protected override void Task(int index)
        {
            if(index == 0)
            {
                conv.Value = 0;
                conv.Limit = 36;
                conv.Enabled = true;
            }
            else if(index == 1)
            {
                conv.Enabled = false;
            }
        }

        private readonly LimitTimer conv;
        private uint temp;
    }

    /// <summary>RNG (Reference Manual 21): START, STOP; VALRDY every 167 us (with bias correction off: 64 us); SHORTS VALRDY_STOP; CONFIG DERCEN; VALUE.</summary>
    public class NRF51_RNG : NRF51_Peripheral
    {
        public NRF51_RNG(IMachine machine) : base(machine)
        {
            tick = new LimitTimer(machine.ClockSource, 1000000, this, "val", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            tick.LimitReached += () =>
            {
                value = (uint)rng.Next(256);
                Event(0);
                if(Short(0))
                {
                    tick.Enabled = false;
                }
            };
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            tick.Enabled = false;
            config = 0;
        }

        protected override uint Read(long offset) => offset == 0x504 ? config : offset == 0x508 ? value : 0;

        protected override void Write(long offset, uint v)
        {
            if(offset == 0x504)
            {
                config = v & 1;
            }
        }

        protected override void Task(int index)
        {
            if(index == 0)
            {
                tick.Value = 0;
                tick.Limit = (config & 1) != 0 ? 167UL : 64UL;
                tick.Enabled = true;
            }
            else if(index == 1)
            {
                tick.Enabled = false;
            }
        }

        private readonly LimitTimer tick;
        private readonly Random rng = new Random(51822);
        private uint config, value;
    }

    /// <summary>ECB (Reference Manual 22): STARTECB, STOPECB; ENDECB / ERRORECB; ECBDATAPTR to 16 bytes key, 16 bytes clear text and 16 bytes cipher text in RAM: AES-128.</summary>
    public class NRF51_ECB : NRF51_Peripheral
    {
        public NRF51_ECB(IMachine machine) : base(machine)
        {
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            ptr = 0;
        }

        protected override uint Read(long offset) => offset == 0x504 ? ptr : 0;

        protected override void Write(long offset, uint value)
        {
            if(offset == 0x504)
            {
                ptr = value;
            }
        }

        protected override void Task(int index)
        {
            if(index != 0)
            {
                return;
            }
            try
            {
                var bus = machine.SystemBus;
                var key = new byte[16];
                var clear = new byte[16];
                for(var i = 0; i < 16; i++)
                {
                    key[i] = bus.ReadByte(ptr + (ulong)i);
                    clear[i] = bus.ReadByte(ptr + 16 + (ulong)i);
                }
                using(var aes = Aes.Create())
                {
                    aes.Key = key;
                    var c = aes.EncryptEcb(clear, PaddingMode.None);
                    for(var i = 0; i < 16; i++)
                    {
                        bus.WriteByte(ptr + 32 + (ulong)i, c[i]);
                    }
                }
                Event(0);
            }
            catch(Exception)
            {
                Event(1);
            }
        }

        private uint ptr;
    }

    /// <summary>
    /// WDT (Reference Manual 23): START; TIMEOUT event; RUNSTATUS, REQSTATUS, CRV (32.768 kHz ticks), RREN, CONFIG,
    /// RR[0-7] (0x6E524635 reloads once all enabled requests are in). Timeout: TIMEOUT, then a reset 2 ticks later
    /// (RESETREAS.DOG).
    /// </summary>
    public class NRF51_WDT : NRF51_Peripheral
    {
        public NRF51_WDT(IMachine machine, NRF51_PowerClock power = null) : base(machine)
        {
            this.power = power;
            timer = new LimitTimer(machine.ClockSource, 32768, this, "wdt", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += () =>
            {
                Event(0);
                this.Log(LogLevel.Info, "Watchdog timeout");
                power?.ChipReset(1u << 1);
            };
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            timer.Enabled = false;
            running = false;
            crv = 0xFFFFFFFF;
            rren = 1;
            config = 1;
            req = 0;
        }

        protected override uint Read(long offset)
        {
            if(offset >= 0x600 && offset < 0x620)
            {
                return 0;
            }
            switch(offset)
            {
            case 0x400: return running ? 1u : 0;
            case 0x404: return rren & ~req;
            case 0x504: return crv;
            case 0x508: return rren;
            case 0x50C: return config;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            if(offset >= 0x600 && offset < 0x620)
            {
                if(value == 0x6E524635 && running)
                {
                    req |= 1u << (int)((offset - 0x600) / 4);
                    if((req & rren) == rren)
                    {
                        req = 0;
                        Start();
                    }
                }
                return;
            }
            if(running)
            {
                return;                                         // configuration is locked while running
            }
            switch(offset)
            {
            case 0x504: crv = Math.Max(0xFu, value); break;
            case 0x508: rren = value & 0xFF; break;
            case 0x50C: config = value & 9; break;
            }
        }

        protected override void Task(int index)
        {
            if(index == 0 && !running)
            {
                running = true;
                Start();
            }
        }

        private void Start()
        {
            timer.Enabled = false;
            timer.Value = 0;
            timer.Limit = crv + 1UL;
            timer.Enabled = true;
        }

        private readonly NRF51_PowerClock power;
        private readonly LimitTimer timer;
        private uint crv, rren, config, req;
        private bool running;
    }

    /// <summary>
    /// LPCOMP (Reference Manual 33): START, STOP, SAMPLE tasks; READY, DOWN, UP, CROSS events; SHORTS (READY_SAMPLE,
    /// READY_STOP, DOWN_STOP, UP_STOP, CROSS_STOP); RESULT, ENABLE, PSEL (AIN0-7), REFSEL (1/8-7/8 VDD, AREF),
    /// EXTREFSEL, ANADETECT. Compares the ADC model's input voltages; a change of the result gives UP/DOWN and CROSS.
    /// </summary>
    public class NRF51_LPCOMP : NRF51_Peripheral
    {
        public NRF51_LPCOMP(IMachine machine, NRF51_ADC adc) : base(machine)
        {
            this.adc = adc;
            adc.VoltageChanged += Compare;
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            enable = 0;
            psel = refsel = extref = anadetect = 0;
            running = false;
            result = 0;
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x400: return result;
            case 0x500: return enable;
            case 0x504: return psel;
            case 0x508: return refsel;
            case 0x50C: return extref;
            case 0x520: return anadetect;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x500: enable = value & 3; break;
            case 0x504: psel = value & 7; break;
            case 0x508: refsel = value & 7; break;
            case 0x50C: extref = value & 1; break;
            case 0x520: anadetect = value & 3; break;
            }
        }

        protected override void Task(int index)
        {
            if(enable == 0)
            {
                return;
            }
            switch(index)
            {
            case 0:
                running = true;
                result = Above() ? 1u : 0;
                Event(0);                                       // READY
                if(Short(0))
                {
                    Task(2);
                }
                if(Short(1))
                {
                    running = false;
                }
                break;
            case 1:
                running = false;
                break;
            case 2:
                if(running)
                {
                    result = Above() ? 1u : 0;
                }
                break;
            }
        }

        private bool Above()
        {
            var vin = adc.GetVoltage((int)psel);
            var vref = refsel == 7 ? (extref == 0 ? adc.ExtRef0 : adc.ExtRef1) : adc.Vdd * (refsel + 1) / 8.0;
            return vin > vref;
        }

        private void Compare()
        {
            if(!running)
            {
                return;
            }
            var r = Above() ? 1u : 0;
            if(r == result)
            {
                return;
            }
            result = r;
            Event(r != 0 ? 2 : 1);
            Event(3);
            if((r != 0 && Short(3)) || (r == 0 && Short(2)) || Short(4))
            {
                running = false;
            }
        }

        private readonly NRF51_ADC adc;
        private uint enable, psel, refsel, extref, anadetect, result;
        private bool running;
    }

    /// <summary>
    /// QDEC (Reference Manual 34): START, STOP, READCLRACC tasks; SAMPLERDY, REPORTRDY, ACCOF events; SHORTS
    /// REPORTRDY_READCLRACC, SAMPLERDY_STOP; ENABLE, LEDPOL, SAMPLEPER (128 us x 2^n), SAMPLE, REPORTPER (10, 40, 80,
    /// 120, 160, 200, 240, 280 samples), ACC, ACCREAD, PSELLED/A/B, DBFEN, LEDPRE, ACCDBL, ACCDBLREAD. Samples the A/B
    /// pins from the GPIO model each sample period and decodes them (invalid double transitions count in ACCDBL); the
    /// LED pin (PSELLED, LEDPOL) pulses at each sample.
    /// </summary>
    public class NRF51_QDEC : NRF51_Peripheral
    {
        public NRF51_QDEC(IMachine machine, NRF51_GPIO gpio) : base(machine)
        {
            this.gpio = gpio;
            tick = new LimitTimer(machine.ClockSource, 1000000, this, "sample", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            tick.LimitReached += () =>
            {
                // the LED lights LEDPRE us before the sample (an encoder reflects its light)
                Led(true);
                pre.Value = 0;
                pre.Limit = Math.Max(1u, ledpre);
                pre.Enabled = true;
            };
            pre = new LimitTimer(machine.ClockSource, 1000000, this, "ledpre", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            pre.LimitReached += Sample;
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            tick.Enabled = false;
            enable = ledpol = sampleper = reportper = 0;
            acc = accread = 0;
            accdbl = accdblread = 0;
            sample = 0;
            pselLed = pselA = pselB = 0xFFFFFFFF;
            dbfen = 0;
            ledpre = 0x10;
            samples = 0;
            primed = false;                                 // the first sample after reset only sets the reference
        }

        protected override uint Read(long offset)
        {
            switch(offset)
            {
            case 0x500: return enable;
            case 0x504: return ledpol;
            case 0x508: return sampleper;
            case 0x50C: return (uint)sample;
            case 0x510: return reportper;
            case 0x514: return (uint)acc;
            case 0x518: return (uint)accread;
            case 0x51C: return pselLed;
            case 0x520: return pselA;
            case 0x524: return pselB;
            case 0x528: return dbfen;
            case 0x540: return ledpre;
            case 0x544: return accdbl;
            case 0x548: return accdblread;
            default: return 0;
            }
        }

        protected override void Write(long offset, uint value)
        {
            switch(offset)
            {
            case 0x500:
                enable = value & 1;
                if(enable == 0 && pselLed < 32)
                {
                    gpio.SetOverride((int)pselLed, false, false);   // a disabled QDEC lets go of its LED pin
                }
                break;
            case 0x504: ledpol = value & 1; break;
            case 0x508: sampleper = value & 7; break;
            case 0x510: reportper = value & 7; break;
            case 0x51C: pselLed = value; break;
            case 0x520: pselA = value; break;
            case 0x524: pselB = value; break;
            case 0x528: dbfen = value & 1; break;
            case 0x540: ledpre = value & 0x1FF; break;
            }
        }

        protected override void Task(int index)
        {
            switch(index)
            {
            case 0:
                if(enable != 0)
                {
                    Led(false);
                    tick.Value = 0;
                    tick.Limit = 128UL << (int)sampleper;
                    tick.Enabled = true;
                }
                break;
            case 1: tick.Enabled = false; pre.Enabled = false; break;
            case 2: ReadClear(); break;
            }
        }

        // the LED output is lit around each sample (an encoder's light source); its edges are what the SDK's encoder
        // simulator steps on
        private void Led(bool on)
        {
            if(pselLed < 32)
            {
                var activeHigh = (ledpol & 1) != 0;
                gpio.SetOverride((int)pselLed, true, on == activeHigh);
            }
        }

        private int Ab()
        {
            var inputs = gpio.Levels;
            var a = pselA < 32 ? (int)((inputs >> (int)pselA) & 1) : 0;
            var b = pselB < 32 ? (int)((inputs >> (int)pselB) & 1) : 0;
            return a << 1 | b;
        }

        private void Sample()
        {
            var now = Ab();
            Led(false);
            if(!primed)
            {
                primed = true;
                last = now;
            }
            // AB 00 -> 01 -> 11 -> 10 -> 00 counts up (B changes first), the other way down
            int[] order = { 0, 1, 3, 2 };
            var from = Array.IndexOf(order, last);
            var to = Array.IndexOf(order, now);
            var d = (to - from + 4) % 4;
            sample = d == 0 ? 0 : d == 1 ? 1 : d == 3 ? -1 : 2;
            if(d == 2)
            {
                accdbl = Math.Min(15u, accdbl + 1);
            }
            else
            {
                acc = Math.Max(-1024, Math.Min(1023, acc + sample));
            }
            last = now;
            Event(0);                                       // SAMPLERDY
            if(Short(1))
            {
                tick.Enabled = false;
            }
            int[] periods = { 10, 40, 80, 120, 160, 200, 240, 280 };
            if(++samples >= periods[reportper])
            {
                samples = 0;
                if(acc != 0 || accdbl != 0)
                {
                    Event(1);                               // REPORTRDY
                    if(Short(0))
                    {
                        ReadClear();
                    }
                }
            }
        }

        private void ReadClear()
        {
            accread = acc;
            accdblread = accdbl;
            acc = 0;
            accdbl = 0;
        }

        private readonly NRF51_GPIO gpio;
        private readonly LimitTimer tick, pre;
        private uint enable, ledpol, sampleper, reportper, pselLed, pselA, pselB, dbfen, ledpre, accdbl, accdblread;
        private int acc, accread, sample, last, samples;
        private bool primed;
    }

    /// <summary>
    /// NVMC (Reference Manual 6): READY (always), CONFIG (WEN 1, EEN 2), ERASEPAGE, ERASEALL, ERASEPCR0/1, ERASEUICR.
    /// Flash and UICR are plain memories (CPU writes land directly); they start erased (0xFF) and erasing fills them
    /// with 0xFF.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class NRF51_NVMC : IDoubleWordPeripheral, IKnownSize
    {
        public NRF51_NVMC(IMachine machine, MappedMemory flash, MappedMemory uicr = null, int pageSize = 1024)
        {
            this.flash = flash;
            this.uicr = uicr;
            this.pageSize = pageSize;
            // a new chip comes erased (0xFF), not zeroed: the MBR, for one, reads erased words as "nothing configured"
            Fill(flash, 0, (int)flash.Size);
            if(uicr != null)
            {
                Fill(uicr, 0, (int)uicr.Size);
            }
        }

        public long Size => 0x1000;

        public void Reset()
        {
            config = 0;
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x400: return 1;
            case 0x504: return config;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x504: config = value & 3; break;
            case 0x508:
            case 0x510:
                if(config == 2 && value < flash.Size)
                {
                    Fill(flash, value & ~(uint)(pageSize - 1), pageSize);
                }
                break;
            case 0x50C:
                if(config == 2 && value == 1)
                {
                    Fill(flash, 0, (int)flash.Size);
                    if(uicr != null)
                    {
                        Fill(uicr, 0, (int)uicr.Size);
                    }
                }
                break;
            case 0x514:
                if(config == 2 && value == 1 && uicr != null)
                {
                    Fill(uicr, 0, (int)uicr.Size);
                }
                break;
            }
        }

        private static void Fill(MappedMemory m, long start, int count)
        {
            var ff = Enumerable.Repeat((byte)0xFF, count).ToArray();
            m.WriteBytes(start, ff, 0, count);
        }

        private readonly MappedMemory flash, uicr;
        private readonly int pageSize;
        private uint config;
    }

    /// <summary>
    /// RADIO (Reference Manual 17) register file with the task/event sequence of the state machine (TXEN/RXEN to
    /// READY, START to ADDRESS, PAYLOAD and END, DISABLE to DISABLED, the shortcuts READY_START, END_DISABLE,
    /// DISABLED_TXEN, DISABLED_RXEN, ADDRESS_RSSISTART, END_START, ADDRESS_BCSTART); no packets go on air, a received
    /// packet never arrives. Lets radio set-up code run; not a radio link.
    /// </summary>
    public class NRF51_Radio : NRF51_Peripheral
    {
        public NRF51_Radio(IMachine machine) : base(machine)
        {
            step = new LimitTimer(machine.ClockSource, 1000000, this, "step", limit: ulong.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            step.LimitReached += Next;
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            step.Enabled = false;
            regs.Clear();
            state = 0;
            pending = null;
        }

        protected override uint Read(long offset)
        {
            if(offset == 0x550)
            {
                return state;
            }
            return regs.TryGetValue(offset, out var v) ? v : (offset == 0x548 ? 0x7Fu : 0);
        }

        protected override void Write(long offset, uint value)
        {
            regs[offset] = value;
        }

        protected override void Task(int index)
        {
            switch(index)
            {
            case 0: Go(9, 140, "READY", 0); break;          // TXEN -> TXIDLE (state 10) after ramp-up
            case 1: Go(1, 140, "READY", 0); break;          // RXEN -> RXIDLE (2)
            case 2:                                         // START
                if(state == 10)
                {
                    state = 11;
                    Go(11, 40, "ADDRESS", 1);
                }
                else if(state == 2)
                {
                    state = 3;                              // RX: waits for a packet that never comes
                }
                break;
            case 3: if(state == 3) { state = 2; } break;    // STOP
            case 4: Go(12, 5, "DISABLED", 4); break;        // DISABLE
            }
        }

        private void Go(uint transient, ulong us, string evt, int eventIndex)
        {
            state = transient;
            pending = eventIndex;
            step.Enabled = false;
            step.Value = 0;
            step.Limit = Math.Max(1, us);
            step.Enabled = true;
        }

        private void Next()
        {
            var e = pending ?? -1;
            pending = null;
            switch(e)
            {
            case 0:                                         // READY
                state = state == 9 ? 10u : 2u;
                Event(0);
                if(Short(0))
                {
                    Task(2);
                }
                break;
            case 1:                                         // ADDRESS -> PAYLOAD -> END
                Event(1);
                Event(2);
                Event(3);
                state = 10;
                if(Short(1))
                {
                    Task(4);
                }
                else if(Short(5))
                {
                    Task(2);
                }
                break;
            case 4:                                         // DISABLED
                state = 0;
                Event(4);
                if(Short(2))
                {
                    Task(0);
                }
                else if(Short(3))
                {
                    Task(1);
                }
                break;
            }
        }

        private readonly LimitTimer step;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private uint state;
        private int? pending;
    }
}
