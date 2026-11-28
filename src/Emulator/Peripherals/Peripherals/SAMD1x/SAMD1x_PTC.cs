//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// PTC (peripheral touch controller) of the SAM D10/D11/D21. Microchip has not published its registers; this
    /// follows the map that Adafruit's FreeTouch library (MIT) derived from the QTouch library:
    /// CTRLA 0x00 (SWRESET, ENABLE, RUNINSTANDBY), CTRLB 0x01 (SYNCFLAG, always clear here), 0x04 (unknown, kept),
    /// CTRLC 0x05 (INIT), INTDISABLE 0x08 / INTENABLE 0x09 / INTFLAGS 0x0A (EOC bit 0, WCO bit 1; flags clear by
    /// writing one), FREQCTRL 0x0C (SAMPLEDELAY, FREQSPREADEN), CONVCTRL 0x0D (ADCACCUM bits 2:0, CONVERT bit 7),
    /// YSELECT 0x10/0x11, XSELECT 0x12/0x13, YENABLE 0x14/0x15, XENABLE 0x16/0x17, COMPCAP 0x18/0x19, INTCAP 0x1A,
    /// SERRES 0x1B, RESULT 0x1C/0x1D, BURSTMODE 0x20, WCO mode 0x21 and thresholds 0x24 / 0x26.
    /// <list type="bullet">
    /// <item>A conversion (CONVCTRL.CONVERT) measures the selected Y line (self capacitance) after 2^ADCACCUM
    /// samples of about 20 us: RESULT = 2^ADCACCUM x (<see cref="Baseline"/> + touch delta of the line), at most
    /// 0xFFFF; then CONVERT clears and EOC is set (interrupt when enabled).</item>
    /// <item><see cref="Touch"/> / <see cref="Release"/> or <see cref="SetTouchAmount"/> (0..1 of
    /// <see cref="TouchDelta"/>) set what a finger adds on a line.</item>
    /// <item>Window comparator (WCO mode 0x21: 1 above threshold A, 2 below A, 3 inside A..B, 4 outside): sets WCO.</item>
    /// </list>
    /// The real analog front end (compensation, integration capacitor, series resistor, frequency hopping) is
    /// not modelled: those registers keep what is written.
    /// </summary>
    public class SAMD1x_PTC : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_PTC(IMachine machine) : base(machine, 0x400)
        {
            IRQ = new GPIO();
            Baseline = 300;
            TouchDelta = 200;
            control = DefineStore(0x00, 1, 0x07, 0, (_, value) =>
            {
                if((value & 1) != 0)
                {
                    Reset();
                }
            }, "CTRLA");
            Define(0x01, 1, () => 0, (_, __) => { }, "CTRLB");
            DefineStore(0x04, 1, 0xFF, 0, name: "UNK04");
            DefineStore(0x05, 1, 0xFF, 0, name: "CTRLC");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x08, 0x09, 0x0A, 1, interruptEnable, () => flags, value => flags &= ~value);
            DefineStore(0x0C, 1, 0xFF, 0, name: "FREQCTRL");
            convert = DefineStore(0x0D, 1, 0x87, 0, (old, value) =>
            {
                if((value & 0x80) != 0 && (old & 0x80) == 0)
                {
                    Start();
                }
            }, "CONVCTRL");
            ySelect = DefineStore(0x10, 2, 0xFFFF, name: "YSELECT");
            DefineStore(0x12, 2, 0xFFFF, name: "XSELECT");
            DefineStore(0x14, 2, 0xFFFF, name: "YENABLE");
            DefineStore(0x16, 2, 0xFFFF, name: "XENABLE");
            DefineStore(0x18, 2, 0x3FFF, name: "COMPCAP");
            DefineStore(0x1A, 1, 0x3F, name: "INTCAP");
            DefineStore(0x1B, 1, 0x03, name: "SERRES");
            Define(0x1C, 2, () => result, (_, __) => { }, "RESULT");
            DefineStore(0x20, 1, 0xFF, name: "BURSTMODE");
            windowMode = DefineStore(0x21, 1, 0x07, name: "WCOMODE");
            thresholdA = DefineStore(0x24, 2, 0xFFFF, name: "WCOTHRESHA");
            thresholdB = DefineStore(0x26, 2, 0xFFFF, name: "WCOTHRESHB");
        }

        public override void Reset()
        {
            base.Reset();
            flags = 0;
            result = 0;
            generation++;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        /// <summary>The per-sample count of an untouched line.</summary>
        public uint Baseline { get; set; }

        /// <summary>What a full touch adds per sample.</summary>
        public uint TouchDelta { get; set; }

        public void Touch(int yLine) => SetTouchAmount(yLine, 1);

        public void Release(int yLine) => SetTouchAmount(yLine, 0);

        public void SetTouchAmount(int yLine, double amount)
        {
            if(yLine < 0 || yLine >= Lines)
            {
                this.Log(LogLevel.Warning, "Y line {0} out of range", yLine);
                return;
            }
            touch[yLine] = Math.Max(0, Math.Min(1, amount));
        }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((flags & interruptEnable.Value) != 0);
        }

        private void Start()
        {
            if(!control.Bit(1))
            {
                this.Log(LogLevel.Warning, "Conversion started while disabled");
            }
            var samples = 1 << (int)convert.Field(0, 3);
            var current = ++generation;
            machine.ScheduleAction(TimeInterval.FromMicroseconds((ulong)(20 * samples)), _ =>
            {
                if(current == generation)
                {
                    Complete(samples);
                }
            });
        }

        private void Complete(int samples)
        {
            double perSample = Baseline;
            var selected = ySelect.Value;
            for(var line = 0; line < Lines; line++)
            {
                if((selected & (1u << line)) != 0)
                {
                    perSample += touch[line] * TouchDelta;
                }
            }
            result = (uint)Math.Min(0xFFFF, perSample * samples);
            convert.Value &= ~0x80u;
            flags |= 1;   // EOC
            if(WindowMatch())
            {
                flags |= 2;   // WCO
            }
            UpdateInterrupts();
        }

        private bool WindowMatch()
        {
            var a = thresholdA.Value;
            var b = thresholdB.Value;
            switch(windowMode.Value & 7)
            {
            case 1:
                return result > a;
            case 2:
                return result < a;
            case 3:
                return result >= a && result <= b;
            case 4:
                return result < a || result > b;
            default:
                return false;
            }
        }

        private uint flags;
        private uint result;
        private ulong generation;
        private readonly double[] touch = new double[Lines];
        private readonly Store control;
        private readonly Store convert;
        private readonly Store ySelect;
        private readonly Store windowMode;
        private readonly Store thresholdA;
        private readonly Store thresholdB;
        private readonly Store interruptEnable;

        private const int Lines = 16;
    }
}
