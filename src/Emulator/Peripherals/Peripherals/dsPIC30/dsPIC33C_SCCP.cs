//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33C SCCP/MCCP capture/compare/PWM module, timer modes (CCP1 at 0x0950, stride 0x24 up to CCP9 at 0x0A70):
    /// CCPxCON1L (+0x00), CON1H (+0x02), CON2L (+0x04), CON2H (+0x06), CON3L (+0x08), CON3H (+0x0A), STATL (+0x0C),
    /// STATH (+0x0E), TMRL (+0x10), TMRH (+0x12), PRL (+0x14), PRH (+0x16), RAL (+0x18), RAH (+0x1A), RBL (+0x1C), RBH (+0x1E),
    /// BUFL (+0x20), BUFH (+0x22).
    ///
    /// Run: CCPON (CON1L bit 15) with CCSEL = 0 and MOD = 0000 (timer mode). Clock per CLKSEL (MCCP; SCCP always FOSC/2):
    /// 000 FOSC/2 (Fcy), 010 FOSC (2 Fcy); the others (REFCLKO, CLCx, TCKIx) are not modelled and count at Fcy. Prescaler
    /// TMRPS 1/4/16/64. T32 = 0: dual 16-bit timers; the primary CCPxTMRL counts to CCPxPRL and restarts (period
    /// PRL + 1), raising the timer interrupt (<see cref="TimerIRQ"/>, CCTxIF); the secondary CCPxTMRH counts to CCPxPRH and
    /// raises the compare interrupt (<see cref="IRQ"/>, CCPxIF). T32 = 1: one 32-bit timer TMRH:TMRL to PRH:PRL, TimerIRQ on
    /// the period match. Sources: dsPIC33CK data sheet, SCCP chapter (CCPxCON1L, General Purpose Timer).
    /// Not modelled: output compare / PWM / input capture modes (MOD != 0000 or CCSEL = 1: registers are stored, the timer
    /// runs as in timer mode), sync and trigger inputs (CON1H), gating (CON2L), output pins, ALTSYNC.
    /// </summary>
    public class dsPIC33C_SCCP : dsPIC30_Sfr
    {
        public dsPIC33C_SCCP(IMachine machine, IdsPIC_System system = null, ulong frequency = 4000000, bool multiOutput = false)
            : base(machine, 0x24)
        {
            this.system = system;
            fallback = frequency;
            this.multiOutput = multiOutput;
            IRQ = new GPIO();
            TimerIRQ = new GPIO();
            primary = new LimitTimer(machine.ClockSource, frequency, this, "tmrl", limit: 0x100000000UL, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            secondary = new LimitTimer(machine.ClockSource, frequency, this, "tmrh", limit: 0x10000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            primary.LimitReached += () => TimerIRQ.Blink();
            secondary.LimitReached += () => IRQ.Blink();
            if(system != null)
            {
                system.ClockChanged += _ => Apply();
                system.PowerChanged += _ => Apply();
            }
            Reset();
        }

        /// <summary>CCPxIF: compare / capture event (secondary timer period in dual 16-bit timer mode).</summary>
        public GPIO IRQ { get; }

        /// <summary>CCTxIF: timer period match.</summary>
        public GPIO TimerIRQ { get; }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x14 / 2] = 0xFFFF;              // PRL, PRH reset 0xFFFF (device pack)
            regs[0x16 / 2] = 0xFFFF;
            primary.Enabled = false;
            secondary.Enabled = false;
            primary.Value = 0;
            secondary.Value = 0;
            IRQ.Unset();
            TimerIRQ.Unset();
        }

        protected override ushort Read(long offset)
        {
            if(offset == 0x10 || offset == 0x12)
            {
                SyncCounters();
            }
            return offset / 2 < regs.Length ? regs[offset / 2] : (ushort)0;
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            if(offset / 2 >= regs.Length)
            {
                return;
            }
            SyncCounters();
            regs[offset / 2] = Merge(regs[offset / 2], value, mask);
            if(offset == 0x00 && (regs[0] & 0x0010) == 0 && (regs[0] & 0xF) != 0)
            {
                this.Log(LogLevel.Warning, "output compare/PWM mode {0} is not modelled: the time base runs as a timer", regs[0] & 0xF);
            }
            if(offset == 0x00 && (regs[0] & 0x0010) != 0)
            {
                this.Log(LogLevel.Warning, "input capture is not modelled: the time base runs as a timer");
            }
            if(offset == 0x00 || offset == 0x10 || offset == 0x12 || offset == 0x14 || offset == 0x16)
            {
                Apply();
            }
        }

        private bool On => (regs[0] & 0x8000) != 0;
        private bool T32 => (regs[0] & 0x0020) != 0;
        private ulong Fcy => system?.CpuFrequency ?? fallback;

        private ulong Clock
        {
            get
            {
                var sel = multiOutput ? (regs[0] >> 8) & 7 : 0;
                return sel == 2 ? 2 * Fcy : Fcy;
            }
        }

        private bool Frozen
        {
            get
            {
                var power = system?.PowerState ?? dsPIC30_PowerState.Run;
                return (power == dsPIC30_PowerState.Sleep && (regs[0] & 0x1000) == 0) || (power == dsPIC30_PowerState.Idle && (regs[0] & 0x2000) != 0);
            }
        }

        // copy the running counts into TMRL/TMRH
        private void SyncCounters()
        {
            if(!primary.Enabled && !secondary.Enabled)
            {
                return;
            }
            if(T32)
            {
                var v = primary.Value;
                regs[0x10 / 2] = (ushort)v;
                regs[0x12 / 2] = (ushort)(v >> 16);
            }
            else
            {
                regs[0x10 / 2] = (ushort)primary.Value;
                regs[0x12 / 2] = (ushort)secondary.Value;
            }
        }

        private void Apply()
        {
            primary.Enabled = false;
            secondary.Enabled = false;
            var run = On && !Frozen;
            var div = new ulong[] { 1, 4, 16, 64 }[(regs[0] >> 6) & 3];
            primary.Frequency = Math.Max(1, Clock);
            secondary.Frequency = Math.Max(1, Clock);
            primary.Divider = div;
            secondary.Divider = div;
            if(T32)
            {
                var pr = ((ulong)regs[0x16 / 2] << 16) | regs[0x14 / 2];
                var tmr = ((ulong)regs[0x12 / 2] << 16) | regs[0x10 / 2];
                primary.Value = 0;
                primary.Limit = pr + 1;
                primary.Value = Math.Min(tmr, pr);
                primary.Enabled = run;
            }
            else
            {
                var prl = (ulong)regs[0x14 / 2];
                var prh = (ulong)regs[0x16 / 2];
                primary.Value = 0;
                primary.Limit = prl + 1;
                primary.Value = Math.Min(regs[0x10 / 2], prl);
                secondary.Value = 0;
                secondary.Limit = prh + 1;
                secondary.Value = Math.Min(regs[0x12 / 2], prh);
                primary.Enabled = run;
                secondary.Enabled = run;
            }
        }

        private readonly ushort[] regs = new ushort[0x12];
        private readonly LimitTimer primary, secondary;
        private readonly IdsPIC_System system;
        private readonly ulong fallback;
        private readonly bool multiOutput;
    }
}
