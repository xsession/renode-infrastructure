//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    // Ambiq Apollo3 CTIMER block at 0x40008000 (CTIMER_Type of apollo3.h, size 0x310): the eight 16-bit counter/timer pairs
    // A0/B0..A7/B7 and the 32-bit system timer STIMER share it, so one model covers both.
    //
    // STIMER (0x140-0x1FC, 0x300-0x30C): STCFG (CLKSEL b3:0, COMPARE_A..H_EN b15:8, CLEAR b30, FREEZE b31, reset 0x80000000),
    // STTMR, CAPTURECONTROL, SCMPR0-7, SCAPT0-3, SNVR0-3, STMINTEN/STAT/CLR/SET (COMPAREA..H b7:0, OVERFLOW b8,
    // CAPTUREA..D b12:9). Writing SCMPRn sets the compare value to STTMR + the written delta, reading gives the absolute
    // value (am_hal_stimer_compare_delta_set checks exactly that). A compare sets its status bit when the counter reaches it
    // (enabled in STCFG); IRQ outputs: 0-7 = STIMER_CMPR0..7 (NVIC 23-30), 8 = STIMER (NVIC 22: overflow and capture).
    // Clocks (CTIMER_STCFG_CLKSEL_Enum): 1 HFRC/16 = 3 MHz, 2 HFRC/256 = 187.5 kHz, 3 XTAL 32768 Hz, 4 XTAL/2, 5 XTAL/32,
    // 6 LFRC ~1 kHz (1024 Hz here); 7/8 (CTIMER 0A/0B as prescaler) are not supported. Capture (pad selection in the
    // GPIO block's STMRCAP) is not modelled: SCAPT reads 0.
    //
    // Counter/timers (0x00-0x11C, 0x200-0x20C): TMRn (A b15:0, B b31:16), CMPRAn/CMPRBn (CMPR0 b15:0, CMPR1 b31:16),
    // CTRLn (A: EN b0, CLK b5:1, FN b8:6, IE0 b9, IE1 b10, CLR b11, POL b12; B the same at +16; CTLINK b31), AUXn,
    // CMPRAUX, GLOBEN (reset 0xFFFF, ENAn/ENBn gate the halves), OUTCFG0-3, INCFG, INTEN/INTSTAT/INTCLR/INTSET
    // (C0 interrupt of A_n bit 2n, of B_n bit 2n+1; C1 interrupts at +16). One IRQ output CTIMER_IRQ (NVIC 14).
    // A CMPR field counts as n+1 clocks (am_hal_ctimer.c, am_hal_ctimer_period_set). Modelled functions:
    //   FN 0 single count: count to CMPR0, C0 interrupt, stop;  FN 1 repeated count: the same and restart (period CMPR0+1);
    //   FN 2/3 pulse once/continuous, 4/5 patterns, 7 alternate PWM: period CMPR1+1, C1 interrupt at its end (no C0);
    //   FN 6 continuous: free run over 16 bits (32 linked), no compare interrupts.
    // CTLINK joins A and B into one 32-bit counter run by A's settings (compare = CMPR0B:CMPR0A, interrupt bits of A).
    // Clocks (CTIMER_CTRL0_TMRA0CLK_Enum): HFRC 48 MHz /4 /16 /256 /1024 /4096, XT 32768 Hz /1 /2 /4 /8 /16 /32 /128,
    // LFRC (1024 Hz here) /1 /2 /32 /1024, RTC 100 Hz, HCLK/4 (HCLK taken as 48 MHz). Not modelled: TMRPIN and the
    // chained CTIMER/buck clock sources, timer output pins (PWM levels on pads), triggers (AUX), pattern bits.
    public class AmbiqApollo3_CounterTimer : IDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public AmbiqApollo3_CounterTimer(IMachine machine)
        {
            this.machine = machine;
            var connections = new System.Collections.Generic.Dictionary<int, IGPIO>();
            for(var i = 0; i < 9; i++)
            {
                stIrq[i] = new GPIO();
                connections[i] = stIrq[i];
            }
            Connections = new System.Collections.ObjectModel.ReadOnlyDictionary<int, IGPIO>(connections);
            CtimerIRQ = new GPIO();

            systemTimer = new LimitTimer(machine.ClockSource, 1, this, "stimer", uint.MaxValue + 1UL, Direction.Ascending,
                enabled: false, workMode: WorkMode.Periodic, eventEnabled: true, autoUpdate: true);
            systemTimer.LimitReached += () => { stStatus |= 1u << 8; UpdateStimerIRQ(); };
            for(var i = 0; i < 8; i++)
            {
                var j = i;
                compareTimers[i] = new LimitTimer(machine.ClockSource, 1, this, $"stimer_cmp{i}", uint.MaxValue + 1UL, Direction.Ascending,
                    enabled: false, workMode: WorkMode.OneShot, eventEnabled: true);
                compareTimers[i].LimitReached += () =>
                {
                    stStatus |= 1u << j;
                    UpdateStimerIRQ();
                };
            }
            for(var i = 0; i < 16; i++)
            {
                var h = i;
                halves[i] = new LimitTimer(machine.ClockSource, 1, this, $"ctimer{i / 2}{(i % 2 == 0 ? 'A' : 'B')}", 0x10000, Direction.Ascending,
                    enabled: false, workMode: WorkMode.Periodic, eventEnabled: true, autoUpdate: true);
                halves[i].LimitReached += () => HalfLimitReached(h);
            }
            Reset();
        }

        public void Reset()
        {
            systemTimer.Reset();
            systemTimer.Frequency = 1;
            systemTimer.Limit = uint.MaxValue + 1UL;
            foreach(var t in compareTimers)
            {
                t.Reset();
            }
            foreach(var t in halves)
            {
                t.Reset();
            }
            Array.Clear(compareValue, 0, compareValue.Length);
            Array.Clear(snvr, 0, snvr.Length);
            Array.Clear(tmrCmprA, 0, tmrCmprA.Length);
            Array.Clear(tmrCmprB, 0, tmrCmprB.Length);
            Array.Clear(tmrCtrl, 0, tmrCtrl.Length);
            Array.Clear(tmrAuxA, 0, tmrAuxA.Length);
            Array.Clear(tmrAuxB, 0, tmrAuxB.Length);
            Array.Clear(tmrAux, 0, tmrAux.Length);
            stcfg = 0x80000000;
            captureControl = 0;
            stEnable = 0;
            stStatus = 0;
            globen = 0xFFFF;
            outcfg[0] = outcfg[1] = outcfg[2] = 0x24922292;
            outcfg[3] = 0x12;
            incfg = 0;
            intEnable = 0;
            intStatus = 0;
            foreach(var irq in stIrq)
            {
                irq.Unset();
            }
            CtimerIRQ.Unset();
        }

        public long Size => 0x310;

        public GPIO CtimerIRQ { get; }

        public System.Collections.Generic.IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public uint SystemTimerValue
        {
            get
            {
                SyncTime();
                return (uint)systemTimer.Value;
            }
        }

        public ulong SystemTimerFrequency => StimerFrequency();

        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0x100)
            {
                var n = (int)(offset / 0x20);
                switch(offset % 0x20)
                {
                case 0x00: return ReadTmr(n);
                case 0x04: return tmrCmprA[n];
                case 0x08: return tmrCmprB[n];
                case 0x0C: return tmrCtrl[n];
                case 0x14: return tmrAuxA[n];
                case 0x18: return tmrAuxB[n];
                case 0x1C: return tmrAux[n];
                default: return 0;
                }
            }
            switch(offset)
            {
            case 0x100: return globen;
            case 0x104: return outcfg[0];
            case 0x108: return outcfg[1];
            case 0x10C: return outcfg[2];
            case 0x114: return outcfg[3];
            case 0x118: return incfg;
            case 0x140: return stcfg;
            case 0x144: return SystemTimerValue;
            case 0x148: return captureControl;
            case 0x200: return intEnable;
            case 0x204: return intStatus;
            case 0x300: return stEnable;
            case 0x304: return stStatus;
            case 0x208: case 0x20C: case 0x308: case 0x30C: return 0;
            }
            if(offset >= 0x150 && offset <= 0x16C)
            {
                return compareValue[(offset - 0x150) / 4];
            }
            if(offset >= 0x1E0 && offset <= 0x1EC)
            {
                return 0; // SCAPT: capture not modelled
            }
            if(offset >= 0x1F0 && offset <= 0x1FC)
            {
                return snvr[(offset - 0x1F0) / 4];
            }
            this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0x100)
            {
                var n = (int)(offset / 0x20);
                switch(offset % 0x20)
                {
                case 0x00: WriteTmr(n, value); return;
                case 0x04: tmrCmprA[n] = value; UpdateHalf(2 * n); return;
                case 0x08: tmrCmprB[n] = value; UpdateHalf(2 * n); UpdateHalf(2 * n + 1); return;
                case 0x0C: tmrCtrl[n] = value; UpdateHalf(2 * n); UpdateHalf(2 * n + 1); return;
                case 0x14: tmrAuxA[n] = value; return;
                case 0x18: tmrAuxB[n] = value; return;
                case 0x1C: tmrAux[n] = value; return;
                default: return;
                }
            }
            switch(offset)
            {
            case 0x100:
                globen = value & 0xFFFF;
                for(var h = 0; h < 16; h++)
                {
                    UpdateHalf(h);
                }
                return;
            case 0x104: outcfg[0] = value; return;
            case 0x108: outcfg[1] = value; return;
            case 0x10C: outcfg[2] = value; return;
            case 0x114: outcfg[3] = value; return;
            case 0x118: incfg = value; return;
            case 0x140:
                stcfg = value & 0xC000FF0F;
                UpdateStimer();
                return;
            case 0x144:
                // STTMR is read-only on the bus (am_hal_stimer_counter_get only reads it)
                this.Log(LogLevel.Warning, "STTMR is read-only");
                return;
            case 0x148: captureControl = value & 0xF; return;
            case 0x200: intEnable = value; UpdateCtimerIRQ(); return;
            case 0x204: return;
            case 0x208: intStatus &= ~value; UpdateCtimerIRQ(); return;
            case 0x20C: intStatus |= value; UpdateCtimerIRQ(); return;
            case 0x300: stEnable = value & 0x1FFF; UpdateStimerIRQ(); return;
            case 0x304: return;
            case 0x308: stStatus &= ~(value & 0x1FFF); UpdateStimerIRQ(); return;
            case 0x30C: stStatus |= value & 0x1FFF; UpdateStimerIRQ(); return;
            }
            if(offset >= 0x150 && offset <= 0x16C)
            {
                var i = (int)(offset - 0x150) / 4;
                compareValue[i] = SystemTimerValue + value;
                UpdateCompare(i);
                return;
            }
            if(offset >= 0x1F0 && offset <= 0x1FC)
            {
                snvr[(offset - 0x1F0) / 4] = value;
                return;
            }
            this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
        }

        // ---------------- STIMER ----------------

        private ulong StimerFrequency()
        {
            switch(stcfg & 0xF)
            {
            case 1: return 3000000;
            case 2: return 187500;
            case 3: return 32768;
            case 4: return 16384;
            case 5: return 1024;
            case 6: return LfrcFrequency;
            case 0: return 0;
            default:
                this.Log(LogLevel.Warning, "STCFG CLKSEL {0} (CTIMER as prescaler) is not supported", stcfg & 0xF);
                return 0;
            }
        }

        private bool StimerRunning => (stcfg & (3u << 30)) == 0 && StimerFrequency() != 0;

        private void UpdateStimer()
        {
            SyncTime();
            var frequency = StimerFrequency();
            if(frequency != 0)
            {
                systemTimer.Frequency = frequency;
            }
            if((stcfg & (1u << 30)) != 0)
            {
                systemTimer.Value = 0;
            }
            systemTimer.Enabled = StimerRunning;
            for(var i = 0; i < 8; i++)
            {
                UpdateCompare(i);
            }
        }

        private void UpdateCompare(int i)
        {
            var t = compareTimers[i];
            var enabled = StimerRunning && (stcfg & (1u << (8 + i))) != 0;
            if(!enabled)
            {
                t.Enabled = false;
                return;
            }
            var now = (uint)systemTimer.Value;
            var delta = (ulong)(uint)(compareValue[i] - now);
            if(delta == 0)
            {
                delta = uint.MaxValue + 1UL;
            }
            t.Enabled = false;
            t.Frequency = systemTimer.Frequency;
            t.Limit = delta;
            t.Value = 0;
            t.Enabled = true;
        }

        private void UpdateStimerIRQ()
        {
            var active = stStatus & stEnable;
            for(var i = 0; i < 8; i++)
            {
                stIrq[i].Set((active & (1u << i)) != 0);
            }
            stIrq[8].Set((active & 0x1F00) != 0);
        }

        // ---------------- CTIMER ----------------

        private bool Linked(int n) => (tmrCtrl[n] & (1u << 31)) != 0;

        private uint HalfCtrl(int h) => (tmrCtrl[h / 2] >> (h % 2 == 0 ? 0 : 16)) & 0xFFFF;

        private uint Cmpr0(int h)
        {
            var n = h / 2;
            if(h % 2 == 0 && Linked(n))
            {
                return (tmrCmprA[n] & 0xFFFF) | (tmrCmprB[n] << 16);
            }
            return (h % 2 == 0 ? tmrCmprA[n] : tmrCmprB[n]) & 0xFFFF;
        }

        private uint Cmpr1(int h)
        {
            var n = h / 2;
            if(h % 2 == 0 && Linked(n))
            {
                return (tmrCmprA[n] >> 16) | (tmrCmprB[n] & 0xFFFF0000);
            }
            return (h % 2 == 0 ? tmrCmprA[n] : tmrCmprB[n]) >> 16;
        }

        private bool HalfClock(uint clk, out ulong frequency, out ulong divider)
        {
            frequency = Hfrc;
            divider = 1;
            switch(clk)
            {
            case 1: divider = 4; return true;
            case 2: divider = 16; return true;
            case 3: divider = 256; return true;
            case 4: divider = 1024; return true;
            case 5: divider = 4096; return true;
            case 6: frequency = Xt; return true;
            case 7: frequency = Xt; divider = 2; return true;
            case 8: frequency = Xt; divider = 16; return true;
            case 9: frequency = Xt; divider = 128; return true;
            case 10: frequency = LfrcFrequency; divider = 2; return true;
            case 11: frequency = LfrcFrequency; divider = 32; return true;
            case 12: frequency = LfrcFrequency; divider = 1024; return true;
            case 13: frequency = LfrcFrequency; return true;
            case 14: frequency = 100; return true;
            case 15: frequency = Hclk; divider = 4; return true;
            case 16: frequency = Xt; divider = 4; return true;
            case 17: frequency = Xt; divider = 8; return true;
            case 18: frequency = Xt; divider = 32; return true;
            default: return false;
            }
        }

        private void UpdateHalf(int h)
        {
            var t = halves[h];
            var n = h / 2;
            if(h % 2 == 1 && Linked(n))
            {
                // B is the upper half of the linked 32-bit counter run by A
                t.Enabled = false;
                return;
            }
            var ctrl = HalfCtrl(h);
            var fn = (ctrl >> 6) & 7;
            var bits = Linked(n) ? 32 : 16;
            var fullRange = 1UL << bits;
            if((ctrl & (1u << 11)) != 0)
            {
                // CLR holds the counter at 0
                t.Enabled = false;
                t.Value = 0;
                return;
            }
            var enabled = (ctrl & 1) != 0 && (globen & (1u << h)) != 0;
            ulong limit;
            switch(fn)
            {
            case 0: case 1: limit = Cmpr0(h) + 1UL; break;
            case 6: limit = fullRange; break;
            default: limit = Cmpr1(h) + 1UL; break;
            }
            if(limit > fullRange)
            {
                limit = fullRange;
            }
            if(enabled && !HalfClock((ctrl >> 1) & 0x1F, out var frequency, out var divider))
            {
                this.Log(LogLevel.Warning, "Counter/timer {0}{1}: clock source {2} is not supported", n, h % 2 == 0 ? 'A' : 'B', (ctrl >> 1) & 0x1F);
                enabled = false;
            }
            else
            {
                HalfClock((ctrl >> 1) & 0x1F, out frequency, out divider);
                t.Frequency = frequency;
                t.Divider = divider;
            }
            var mode = (fn == 0 || fn == 2 || fn == 4) ? WorkMode.OneShot : WorkMode.Periodic;
            if(t.Limit != limit || t.Mode != mode)
            {
                var wasEnabled = t.Enabled;
                t.Enabled = false;
                t.Mode = mode;
                t.Limit = limit;
                if(t.Value >= limit)
                {
                    t.Value = 0;
                }
                t.Enabled = wasEnabled;
            }
            if(t.Enabled != enabled)
            {
                t.Enabled = enabled;
            }
        }

        private void HalfLimitReached(int h)
        {
            var ctrl = HalfCtrl(h);
            var fn = (ctrl >> 6) & 7;
            var n = h / 2;
            var aBitIndex = 2 * n + (h % 2);
            if(fn == 6)
            {
                return;
            }
            if(fn == 0 || fn == 1)
            {
                intStatus |= 1u << aBitIndex;      // C0
            }
            else
            {
                intStatus |= 1u << (16 + aBitIndex); // C1
            }
            if(fn == 0 || fn == 2 || fn == 4)
            {
                // one-shot functions stop with EN still set; the counter keeps its last value (as reaching CMPR does)
            }
            UpdateCtimerIRQ();
        }

        private uint ReadTmr(int n)
        {
            SyncTime();
            var a = (uint)halves[2 * n].Value;
            if(Linked(n))
            {
                return a;
            }
            var b = (uint)halves[2 * n + 1].Value;
            return (a & 0xFFFF) | (b << 16);
        }

        private void WriteTmr(int n, uint value)
        {
            // TMR is read-only in apollo3.h (__IM fields); ignore writes
            this.Log(LogLevel.Warning, "TMR{0} is read-only", n);
        }

        private void UpdateCtimerIRQ()
        {
            CtimerIRQ.Set((intStatus & intEnable) != 0);
        }

        private void SyncTime()
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var cpu))
            {
                cpu.SyncTime();
            }
        }

        private readonly IMachine machine;
        private readonly GPIO[] stIrq = new GPIO[9];
        private readonly LimitTimer systemTimer;
        private readonly LimitTimer[] compareTimers = new LimitTimer[8];
        private readonly LimitTimer[] halves = new LimitTimer[16];
        private readonly uint[] compareValue = new uint[8];
        private readonly uint[] snvr = new uint[4];
        private readonly uint[] tmrCmprA = new uint[8];
        private readonly uint[] tmrCmprB = new uint[8];
        private readonly uint[] tmrCtrl = new uint[8];
        private readonly uint[] tmrAuxA = new uint[8];
        private readonly uint[] tmrAuxB = new uint[8];
        private readonly uint[] tmrAux = new uint[8];
        private readonly uint[] outcfg = new uint[4];
        private uint stcfg, captureControl, stEnable, stStatus, globen, incfg, intEnable, intStatus;

        private const ulong Hfrc = 48000000;
        private const ulong Hclk = 48000000;
        private const ulong Xt = 32768;
        private const ulong LfrcFrequency = 1024;
    }
}
