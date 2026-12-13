//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// Signal routing of the F28004x, the 0x1C0 words at 0x7900: INPUTXBAR (0x7900), the X-BAR flags (0x7920),
    /// SYNCSEL/ADCSOCOUTSELECT (0x7940), the DMA and CLA trigger selection (0x7980), EPWMXBAR (0x7A00),
    /// CLBXBAR (0x7A40) and OUTPUTXBAR (0x7A80).
    ///
    /// Inputs (GPIO numbers):
    ///   100 + n  CMPSSn CTRIPH     110 + n  CTRIPL     120 + n  CTRIPOUTH     130 + n  CTRIPOUTL   (n = 1-7)
    ///   140 + k, 144 + k, 148 + k  ADCA, ADCB, ADCC event k (1-4)          160 + n  ECAPn output
    ///   173 CLAHALT               180 + n, 184 + n  SDFM filter n compare high / low
    ///   190 + n, 195 + n          CLBn outputs 4 and 5
    ///   200, 201, 202, 204        sync outputs of EPWM1, EPWM4, EPWM7 and ECAP1
    ///   220 + n, 230 + n          ePWMn SOCA / SOCB
    ///   512 + c, 768 + c, 1024 + c   DMA and CLA trigger, only CLA, only DMA trigger with code c (TI's DMA_TRIGGER_x,
    ///                             CLA_TRIGGER_x)
    ///   1280 + c                  DMA request with code c, active as long as its level is high (SPI FIFOs)
    /// Outputs:
    ///   0-7 ePWM trips 4, 5, 7-12   8-15 OUTPUTXBAR1-8   16-31 INPUT1-16   32-37 sync inputs of EPWM1, EPWM4,
    ///   EPWM7, ECAP1, ECAP4, ECAP6   40-47 CLA tasks 1-8   48-53 DMA channels 1-6   54 SYNCOUT pin
    ///   55, 56 ADCSOCAO, ADCSOCBO   60-67 CLB AUXSIG0-7   70-75 level requests of DMA channels 1-6
    ///
    /// Every enabled multiplexer (MUXENABLE) of an output is ORed, then inverted by OUTINV. The flags latch rising
    /// edges of the X-BAR inputs until cleared. The ePWM and eCAP blocks read the trips and capture sources by
    /// reference (<see cref="TripChanged"/>, <see cref="CaptureSourceChanged"/>); XINT1-5 take their pins from INPUT4, 5, 6, 13 and 14.
    /// </summary>
    public class C2000_F28004x_XBAR : C2000_Peripheral, IGPIOReceiver, INumberedGPIOOutput, IC2000_PinSource
    {
        public C2000_F28004x_XBAR(IMachine machine, C2000_F28004x_GPIO gpio) : base(machine, 0x1C0)
        {
            this.gpio = gpio;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 76; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            gpio.PinChanged += OnPin;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public event Action<int, bool> PinChanged;

        /// <summary>ePWM trip input (1-15) changed.</summary>
        public event Action<int, bool> TripChanged;

        /// <summary>eCAP input (ECCTL0.INPUTSEL code) changed.</summary>
        public event Action<int, bool> CaptureSourceChanged;

        /// <summary>An ePWM register that XLINK can copy was written: ePWM (0-7), word, value.</summary>
        public event Action<int, int, ushort> LinkedWrite;

        public void RaiseLinkedWrite(int epwm, int word, ushort value) => LinkedWrite?.Invoke(epwm, word, value);

        /// <summary>Level of trip input 1-15.</summary>
        public bool Trip(int n) => n < trips.Length && trips[n];

        /// <summary>Level of the eCAP source with this INPUTSEL code.</summary>
        public bool CaptureSource(int code)
        {
            if(code < 16)
            {
                return inputs[code];
            }
            if(code >= 24 && code < 32)
            {
                return Connections[8 + code - 24].IsSet;
            }
            var s = CaptureSourceNumber(code);
            return s < 0 ? false : s >= 1000 ? level[s - 1000] || level[s - 1000 + 10] : level[s];
        }

        public int XintSource(int n)
        {
            var input = n == 0 ? 3 : n == 1 ? 4 : n == 2 ? 5 : n == 3 ? 12 : 13;
            return regs[input];
        }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            for(var i = 0; i < 16; i++)
            {
                regs[i] = 0;
            }
            Array.Clear(flags, 0, 4);
            Array.Clear(level, 0, level.Length);
            Array.Clear(request, 0, request.Length);
            UpdateRequests();
            UpdateInputs();
            UpdateBars();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 1280)
            {
                if(number < 1280 + request.Length)
                {
                    request[number - 1280] = value;
                    UpdateRequests();
                }
                return;
            }
            if(number >= 512)
            {
                if(value)
                {
                    Trigger(number & 0xFF, number < 1024, number < 768 || number >= 1024);
                }
                return;
            }
            if(number < 0 || number >= level.Length || level[number] == value)
            {
                return;
            }
            level[number] = value;
            if(number >= 220 && number < 240)
            {
                SocOut(number, value);
                return;
            }
            if(number >= 200 && number < 205)
            {
                Sync(number - 200, value);
                return;
            }
            if(value)
            {
                Latch(number);
            }
            UpdateBars();
            NotifyCapture(number, value);
        }

        protected override ushort Read(int word)
        {
            if(word >= 0x20 && word < 0x28)
            {
                var f = flags[(word - 0x20) / 2];
                return (ushort)((word & 1) == 0 ? f : f >> 16);
            }
            if(word >= OutputBar + 0x30 && word < OutputBar + 0x36)
            {
                return word == OutputBar + 0x30 ? latch : (ushort)0;
            }
            return regs[word];
        }

        protected override void Write(int word, ushort value)
        {
            if(word >= 0x28 && word < 0x30)
            {
                flags[(word - 0x28) / 2] &= ~((uint)value << (16 * (word & 1)));
                return;
            }
            if(word == OutputBar + 0x32 || word == OutputBar + 0x34)
            {
                if(word == OutputBar + 0x32)
                {
                    latch &= (ushort)~value;        // OUTPUTLATCHCLR
                }
                else
                {
                    latch |= (ushort)(value & 0xFF);
                }
                UpdateBars();
                return;
            }
            if(!Eallow)
            {
                return;
            }
            if(word < 0x10)
            {
                if((Bit(regs[0x1E], word)))
                {
                    return;         // locked
                }
                regs[word] = value;
                UpdateInputs();
                return;
            }
            if(word == 0x1E || word == 0x1F)
            {
                regs[word] |= value;
                return;
            }
            if(word >= EpwmBar && (Bit(regs[(word & ~0x3F) + 0x3E], 0)))
            {
                return;             // TRIPLOCK, AUXSIGLOCK, OUTPUTLOCK
            }
            if((word & 0x3F) == 0x3E && word >= EpwmBar)
            {
                // the lock needs the key 0x5A5A in the upper half, written with one 32-bit store
                return;
            }
            regs[word] = value;
            if(word >= EpwmBar)
            {
                UpdateBars();
            }
            else if(word >= TriggerSelect + 0x16 && word < TriggerSelect + 0x19)
            {
                UpdateRequests();
            }
        }

        private void UpdateRequests()
        {
            for(var ch = 0; ch < 6; ch++)
            {
                Connections[70 + ch].Set(request[(regs[TriggerSelect + 0x16 + ch / 2] >> (8 * (ch % 2))) & 0xFF]);
            }
        }

        protected override void Write32(int word, uint value)
        {
            if(word >= EpwmBar && (word & 0x3F) == 0x3E)
            {
                if(Eallow && value >> 16 == 0x5A5A)
                {
                    regs[word] = (ushort)(value & 1);
                }
                return;
            }
            base.Write32(word, value);
        }

        private void OnPin(int pin, bool value)
        {
            PinChanged?.Invoke(pin, value);
            for(var i = 0; i < 16; i++)
            {
                if(regs[i] == pin && inputs[i] != value)
                {
                    SetInput(i, value);
                }
            }
        }

        private void UpdateInputs()
        {
            for(var i = 0; i < 16; i++)
            {
                // 0xFFFF ties the input high, 0xFFFE low
                var value = regs[i] == 0xFFFF || (regs[i] != 0xFFFE && gpio.PinLevel(regs[i]));
                if(value != inputs[i])
                {
                    SetInput(i, value);
                }
            }
        }

        private void SetInput(int i, bool value)
        {
            inputs[i] = value;
            Connections[16 + i].Set(value);
            CaptureSourceChanged?.Invoke(i, value);
            if(value && i < 14)
            {
                flags[1] |= 1u << (i < 6 ? i : i + 2);
            }
            if(i < 3 || i == 5)
            {
                SetTrip(i + 1, value);
            }
            if(i == 4)
            {
                Sync(5, value);
            }
            if(i == 5)
            {
                Sync(6, value);
            }
            UpdateBars();
        }

        private void SetTrip(int n, bool value)
        {
            if(trips[n] != value)
            {
                trips[n] = value;
                TripChanged?.Invoke(n, value);
            }
        }

        private void UpdateBars()
        {
            if(updating)
            {
                again = true;
                return;
            }
            updating = true;
            do
            {
                again = false;
                for(var n = 0; n < 8; n++)
                {
                    var trip = Output(EpwmBar, n, true) ^ Bit(regs[EpwmBar + 0x38], n);
                    Set(n, trip);
                    SetTrip(TripNumbers[n], trip);
                    Set(60 + n, Output(ClbBar, n, true) ^ Bit(regs[ClbBar + 0x38], n));
                    var raw = Output(OutputBar, n, false);
                    if(raw)
                    {
                        latch |= (ushort)(1 << n);
                    }
                    var pin = (Bit(regs[OutputBar + 0x36], n) ? Bit(latch, n) : raw) ^ Bit(regs[OutputBar + 0x38], n);
                    if(Set(8 + n, pin))
                    {
                        CaptureSourceChanged?.Invoke(24 + n, pin);
                    }
                }
            }
            while(again);
            updating = false;
        }

        private bool Set(int output, bool value)
        {
            if(Connections[output].IsSet == value)
            {
                return false;
            }
            Connections[output].Set(value);
            return true;
        }

        private bool Output(int bar, int n, bool trips)
        {
            var enabled = regs[bar + 0x20 + 2 * n] | ((uint)regs[bar + 0x21 + 2 * n] << 16);
            for(var m = 0; enabled != 0; m++, enabled >>= 1)
            {
                if((enabled & 1) != 0)
                {
                    var select = (regs[bar + 4 * n + m / 8] >> (2 * (m % 8))) & 3;
                    if(Source(m, select, trips))
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        /// <summary>Multiplexer m, input s of the ePWM, CLB (trips) and output X-BARs.</summary>
        private bool Source(int m, int s, bool trips)
        {
            if(m < 14)
            {
                var n = m / 2 + 1;
                var high = trips ? 100 : 120;
                if((m & 1) == 0)
                {
                    switch(s)
                    {
                    case 0: return level[high + n];
                    case 1: return level[high + n] || level[high + 10 + n];
                    case 2: return level[(m < 8 ? 141 : 145) + (m / 2) % 4];
                    default: return level[160 + n];
                    }
                }
                switch(s)
                {
                case 0: return level[high + 10 + n];
                case 1: return m == 13 ? soc[0] : inputs[m / 2];
                case 2: return level[((m / 2) % 2 == 0 ? 190 : 195) + m / 4 + 1];
                default: return m < 8 && level[149 + m / 2];
                }
            }
            switch(m)
            {
            case 14: return s == 2 ? level[148] : s == 3 && syncOut;
            case 15: return s == 1 ? soc[1] : s == 2 && level[199];
            case 17: if(s == 3) { return level[173]; } break;
            }
            if(m < 24)
            {
                var n = (m - 16) / 2 + 1;
                if((m & 1) == 0)
                {
                    return s == 0 ? level[180 + n] : s == 1 && (level[180 + n] || level[184 + n]);
                }
                return s == 0 ? level[184 + n] : s == 1 && trips && inputs[5 + n];
            }
            return s == 1 && trips && (m & 1) == 1 && inputs[10 + (m - 25) / 2];
        }

        private void Latch(int number)
        {
            if(number >= 101 && number < 140)
            {
                var n = (number - 100) % 10;
                var high = (number / 10) % 2 == 0 ? 1 : 0;      // CTRIPH 100.., CTRIPOUTH 120..
                flags[0] |= 1u << (2 * (n - 1) + high + (number >= 120 ? 16 : 0));
            }
            else if(number >= 141 && number <= 152)
            {
                var bit = 23 + number - 141;
                if(bit < 32)
                {
                    flags[1] |= 1u << bit;
                }
                else
                {
                    flags[2] |= 1u << (bit - 32);
                }
            }
            else if(number >= 161 && number <= 167)
            {
                if(number == 167)
                {
                    flags[2] |= 1u << 23;
                }
                else
                {
                    flags[1] |= 1u << (16 + number - 161);
                }
            }
            else if(number >= 181 && number <= 188)
            {
                flags[2] |= number <= 184 ? 1u << (8 + 2 * (number - 181)) : 1u << (7 + 2 * (number - 185));
            }
            else if(number == 173)
            {
                flags[3] |= 1u << 31;
            }
            else if(number >= 191 && number < 200)
            {
                flags[3] |= number < 195 ? 1u << (16 + 2 * (number - 191)) : 1u << (17 + 2 * (number - 196));
            }
        }

        private static int CaptureSourceNumber(int code)
        {
            if(code >= 36 && code < 48)
            {
                // ADCC4 (36) ... ADCC1, ADCB4 ... ADCB1, ADCA4 ... ADCA1 (47)
                return 152 - (code - 36) ;
            }
            if(code >= 64 && code < 68)
            {
                return 185 + code - 64;
            }
            if(code >= 80 && code < 84)
            {
                return 181 + code - 80;
            }
            if(code >= 96 && code < 103)
            {
                return 131 + code - 96;
            }
            if(code >= 108 && code < 115)
            {
                return 121 + code - 108;
            }
            return code >= 120 && code < 127 ? 1121 + code - 120 : -1;
        }

        private void NotifyCapture(int number, bool value)
        {
            if(CaptureSourceChanged == null)
            {
                return;
            }
            for(var code = 36; code < 127; code++)
            {
                var s = CaptureSourceNumber(code);
                if(s == number || (s >= 1000 && (s - 1000 == number || s - 990 == number)))
                {
                    CaptureSourceChanged(code, CaptureSource(code));
                }
            }
        }

        /// <summary>A trigger pulse with this code goes to the CLA tasks and DMA channels that select it.</summary>
        private void Trigger(int code, bool cla, bool dma)
        {
            if(code == 0)
            {
                return;
            }
            for(var t = 0; cla && t < 8; t++)
            {
                if(((regs[TriggerSelect + 6 + t / 2] >> (8 * (t % 2))) & 0xFF) == code)
                {
                    Connections[40 + t].Blink();
                }
            }
            for(var ch = 0; dma && ch < 6; ch++)
            {
                if(((regs[TriggerSelect + 0x16 + ch / 2] >> (8 * (ch % 2))) & 0xFF) == code)
                {
                    Connections[48 + ch].Blink();
                }
            }
        }

        /// <summary>Sync source (SYNCSELECT code) pulse.</summary>
        private void Sync(int source, bool value)
        {
            var select = regs[SyncSelect] | ((uint)regs[SyncSelect + 1] << 16);
            var shifts = new[] { 29, 0, 3, 9, 12, 15 };
            for(var i = 0; i < shifts.Length; i++)
            {
                // EPWM1 is the head of the chain: it has only the external inputs
                if(((select >> shifts[i]) & 7) == source && (i != 0 || source >= 5))
                {
                    Connections[32 + i].Set(value);
                }
            }
            if(((select >> 27) & 3) == source)
            {
                syncOut = value;
                Connections[54].Set(value);
                UpdateBars();
            }
        }

        private void SocOut(int number, bool value)
        {
            var b = number >= 230;
            var n = number - (b ? 231 : 221);
            if(Bit(regs[SyncSelect + (b ? 3 : 2)], n))
            {
                soc[b ? 1 : 0] = value;
                Connections[b ? 56 : 55].Set(value);
                UpdateBars();
            }
        }

        private static readonly int[] TripNumbers = { 4, 5, 7, 8, 9, 10, 11, 12 };

        private readonly ushort[] regs = new ushort[0x1C0];
        private readonly uint[] flags = new uint[4];
        private readonly bool[] level = new bool[260], inputs = new bool[16], trips = new bool[16], soc = new bool[2];
        private ushort latch;
        private bool syncOut, updating, again;
        private readonly C2000_F28004x_GPIO gpio;

        private readonly bool[] request = new bool[256];
        private const int SyncSelect = 0x40, TriggerSelect = 0x80, EpwmBar = 0x100, ClbBar = 0x140, OutputBar = 0x180;
    }
}
