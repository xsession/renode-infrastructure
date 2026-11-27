//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Touch Sensing Input of the Kinetis L family (KL05 RM chapter 39), 16 channels.
    /// <list type="bullet">
    /// <item>A software-triggered scan (DATA.SWTS while GENCS.TSIEN, STM = 0) measures the channel DATA.TSICH
    /// selects and puts its count in TSICNT.</item>
    /// <item>The scan sets EOSF. Without ESOR, a count outside TSHD (THRESL..THRESH) also sets OUTRGF.</item>
    /// <item>TSIIEN raises <c>IRQ</c> on EOSF (ESOR = 1) or OUTRGF (ESOR = 0). DATA.DMAEN turns that into a
    /// <c>DmaRequest</c> pulse.</item>
    /// </list>
    /// Channel counts are <see cref="SetBaseline"/> plus <see cref="TouchDelta"/> while <see cref="Touch"/> holds
    /// them, or anything <see cref="SetCount"/> gives. For a two-electrode slider (the FRDM-KL05Z uses TSI0_IN9
    /// PTA13 and TSI0_IN8 PTB12), <see cref="Slide"/> spreads one touch over both.
    /// </summary>
    public class KinetisL_TSI : BasicDoubleWordPeripheral, IKnownSize
    {
        public KinetisL_TSI(IMachine machine, uint baseline = 500, uint touchDelta = 800) : base(machine)
        {
            this.baseline = baseline;
            TouchDelta = touchDelta;
            IRQ = new GPIO();
            DmaRequest = new GPIO();
            for(var i = 0; i < counts.Length; i++)
            {
                counts[i] = baseline;
            }
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            IRQ.Unset();
        }

        public void SetCount(int channel, uint count)
        {
            CheckChannel(channel);
            counts[channel] = Math.Min(count, 0xFFFF);
        }

        public void SetBaseline(uint count)
        {
            baseline = count;
            for(var i = 0; i < counts.Length; i++)
            {
                counts[i] = baseline;
            }
        }

        public void Touch(int channel, bool touched)
        {
            CheckChannel(channel);
            counts[channel] = touched ? baseline + TouchDelta : baseline;
        }

        /// <summary>A finger at <paramref name="position"/> (0..1) along a slider from electrode a to b.</summary>
        public void Slide(int channelA, int channelB, double position)
        {
            CheckChannel(channelA);
            CheckChannel(channelB);
            position = Math.Max(0, Math.Min(1, position));
            counts[channelA] = baseline + (uint)Math.Round(TouchDelta * (1 - position));
            counts[channelB] = baseline + (uint)Math.Round(TouchDelta * position);
        }

        public void Release()
        {
            SetBaseline(baseline);
        }

        public uint GetCount(int channel) => channel >= 0 && channel < counts.Length ? counts[channel] : 0;

        public uint TouchDelta { get; set; }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public GPIO DmaRequest { get; }

        private void CheckChannel(int channel)
        {
            if(channel < 0 || channel >= counts.Length)
            {
                throw new ArgumentOutOfRangeException(nameof(channel));
            }
        }

        private void Scan()
        {
            if(!enable.Value)
            {
                this.Log(LogLevel.Warning, "Scan started while TSIEN is clear");
                return;
            }
            var count = counts[channelSelect.Value];
            result.Value = count;
            endOfScan.Value = true;
            if(count < thresholdLow.Value || count > thresholdHigh.Value)
            {
                outOfRange.Value = true;
            }
            var interrupt = interruptEnable.Value && (endOfScanSelect.Value ? endOfScan.Value : outOfRange.Value);
            if(interrupt && dmaEnable.Value)
            {
                DmaRequest.Blink();
            }
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            IRQ.Set(interruptEnable.Value && !dmaEnable.Value && (endOfScanSelect.Value ? endOfScan.Value : outOfRange.Value));
        }

        private void DefineRegisters()
        {
            Registers.GeneralControl.Define(this)
                .WithReservedBits(0, 1)
                .WithFlag(1, name: "CURSW")
                .WithFlag(2, out endOfScan, FieldMode.Read | FieldMode.WriteOneToClear, name: "EOSF")
                .WithFlag(3, FieldMode.Read, valueProviderCallback: _ => false, name: "SCNIP")
                .WithFlag(4, out hardwareTrigger, name: "STM")
                .WithFlag(5, name: "STPE")
                .WithFlag(6, out interruptEnable, name: "TSIIEN")
                .WithFlag(7, out enable, name: "TSIEN")
                .WithValueField(8, 5, name: "NSCN")
                .WithValueField(13, 3, name: "PS")
                .WithValueField(16, 3, name: "EXTCHRG")
                .WithValueField(19, 2, name: "DVOLT")
                .WithValueField(21, 3, name: "REFCHRG")
                .WithValueField(24, 4, name: "MODE")
                .WithFlag(28, out endOfScanSelect, name: "ESOR")
                .WithReservedBits(29, 2)
                .WithFlag(31, out outOfRange, FieldMode.Read | FieldMode.WriteOneToClear, name: "OUTRGF")
                .WithWriteCallback((_, __) => UpdateInterrupt());
            Registers.Data.Define(this)
                .WithValueField(0, 16, out result, FieldMode.Read, name: "TSICNT")
                .WithReservedBits(16, 6)
                .WithFlag(22, FieldMode.Write, writeCallback: (_, val) =>
                {
                    if(val && !hardwareTrigger.Value)
                    {
                        Scan();
                    }
                }, name: "SWTS")
                .WithFlag(23, out dmaEnable, name: "DMAEN")
                .WithReservedBits(24, 4)
                .WithValueField(28, 4, out channelSelect, name: "TSICH");
            Registers.Threshold.Define(this)
                .WithValueField(0, 16, out thresholdLow, name: "THRESL")
                .WithValueField(16, 16, out thresholdHigh, name: "THRESH");
        }

        private uint baseline;
        private readonly uint[] counts = new uint[16];

        private IFlagRegisterField endOfScan;
        private IFlagRegisterField hardwareTrigger;
        private IFlagRegisterField interruptEnable;
        private IFlagRegisterField enable;
        private IFlagRegisterField endOfScanSelect;
        private IFlagRegisterField outOfRange;
        private IValueRegisterField result;
        private IFlagRegisterField dmaEnable;
        private IValueRegisterField channelSelect;
        private IValueRegisterField thresholdLow;
        private IValueRegisterField thresholdHigh;

        private enum Registers
        {
            GeneralControl = 0x0,
            Data = 0x4,
            Threshold = 0x8,
        }
    }
}
