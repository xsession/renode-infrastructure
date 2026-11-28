//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// ADC of the SAM D09/D10/D11 (DS40001707 chapter 31): 12-bit SAR with gain stage, averaging, window monitor.
    /// <list type="bullet">
    /// <item>Inputs: AIN0-9 are the pins PA02, PA03, PA04-PA07, PA14, PA15, PA10, PA11 (their voltage from
    /// <c>port SetPinVoltage</c>), the temperature sensor (<see cref="Temperature"/>), the bandgap (1.1 V), scaled
    /// core and I/O supplies (1/4), the DAC. Differential mode (CTRLB.DIFFMODE, MUXNEG) gives a signed result.</item>
    /// <item>References: INT1V (1.0 V), INTVCC0 (VDDANA / 1.48), INTVCC1 (VDDANA / 2), VREFA/VREFB
    /// (<see cref="ExternalReference"/>). GAIN 1x-16x and DIV2. RESSEL 12/10/8 bits or 16 bits averaged
    /// (SAMPLENUM, ADJRES), LEFTADJ, CORREN (offset and gain correction).</item>
    /// <item>A conversion takes the time the ADC clock (GCLK channel / PRESCALER) needs; SWTRIG.START, the START
    /// event or free running start it; INPUTSCAN steps the input. RESRDY, OVERRUN, WINMON flags (write one to
    /// clear, RESRDY also by reading RESULT); RESRDY and WINMON events; DMA trigger RESRDY.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_ADC : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_ADC(IMachine machine, SAMD1x_PORT port, SAMD1x_GCLK gclk, int clockChannel = 19, double supply = 3.3,
            SAMD1x_EVSYS evsys = null, SAMD1x_DMAC dmac = null, int dmaTrigger = 18) : base(machine, 0x30)
        {
            this.port = port;
            this.gclk = gclk;
            this.clockChannel = clockChannel;
            this.supply = supply;
            this.evsys = evsys;
            this.dmac = dmac;
            this.dmaTrigger = dmaTrigger;
            IRQ = new GPIO();
            ExternalReference = supply;
            Temperature = 25;
            control = DefineStore(0x00, 1, 0x07, 0, (_, value) =>
            {
                if((value & 1) != 0)
                {
                    Reset();
                    return;
                }
                MaybeFreeRun();
            }, "CTRLA");
            reference = DefineStore(0x01, 1, 0x8F, name: "REFCTRL");
            averaging = DefineStore(0x02, 1, 0x7F, name: "AVGCTRL");
            DefineStore(0x03, 1, 0x3F, name: "SAMPCTRL");
            controlB = DefineStore(0x04, 2, 0x073F, name: "CTRLB", changed: (_, __) => MaybeFreeRun());
            window = DefineStore(0x08, 1, 0x07, name: "WINCTRL");
            Define(0x0C, 1, () => 0, (value, mask) =>
            {
                if((value & mask & 1) != 0)
                {
                    scanIndex = 0;
                }
                if((value & mask & 2) != 0)
                {
                    Start();
                }
            }, "SWTRIG");
            input = DefineStore(0x10, 4, 0x0FFF_1F1F, name: "INPUTCTRL", changed: (_, __) => scanIndex = 0);
            eventControl = DefineStore(0x14, 1, 0x33, name: "EVCTRL");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x16, 0x17, 0x18, 1, interruptEnable, () => flags, value => { flags &= ~value; UpdateDma(); });
            Define(0x19, 1, () => 0, (_, __) => { }, "STATUS");
            Define(0x1A, 2, () =>
            {
                flags &= ~1u;
                UpdateInterrupts();
                UpdateDma();
                return result;
            }, (_, __) => { }, "RESULT");
            windowLower = DefineStore(0x1C, 2, name: "WINLT");
            windowUpper = DefineStore(0x20, 2, name: "WINUT");
            gainCorrection = DefineStore(0x24, 2, 0x0FFF, name: "GAINCORR");
            offsetCorrection = DefineStore(0x26, 2, 0x0FFF, name: "OFFSETCORR");
            DefineStore(0x28, 2, 0x07FF, name: "CALIB");
            DefineStore(0x2A, 1, 0x01, name: "DBGCTRL");
            evsys?.RegisterUser(12, () => { if(eventControl.Bit(0)) { Start(); } });
            evsys?.RegisterUser(13, () => { if(eventControl.Bit(1)) { scanIndex = 0; Start(); } });
            dmac?.RegisterTrigger(dmaTrigger, () => (flags & 1) != 0);
        }

        public override void Reset()
        {
            base.Reset();
            flags = 0;
            result = 0;
            scanIndex = 0;
            converting = false;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        /// <summary>The die temperature (degrees Celsius) the temperature sensor reports.</summary>
        public double Temperature { get; set; }

        /// <summary>VREFA / VREFB in volts.</summary>
        public double ExternalReference { get; set; }

        /// <summary>The DAC, for its output as an ADC input.</summary>
        public SAMD1x_DAC Dac { get; set; }

        /// <summary>Convenience: the voltage on analog input <paramref name="channel"/> (AINn).</summary>
        public void SetInputVoltage(int channel, double volts)
        {
            if(channel >= 0 && channel < InputPins.Length)
            {
                port.SetPinVoltage(InputPins[channel], volts);
            }
        }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((flags & interruptEnable.Value) != 0);
        }

        private bool Enabled => control.Bit(1);

        private int Resolution
        {
            get
            {
                switch(controlB.Field(4, 2))
                {
                case 2:
                    return 10;
                case 3:
                    return 8;
                default:
                    return 12;
                }
            }
        }

        private double ReferenceVoltage
        {
            get
            {
                switch(reference.Field(0, 4))
                {
                case 0:
                    return 1.0;
                case 1:
                    return supply / 1.48;
                case 2:
                    return supply / 2;
                default:
                    return ExternalReference;
                }
            }
        }

        private double Gain
        {
            get
            {
                var gain = input.Field(24, 4);
                return gain == 0xF ? 0.5 : (1 << (int)Math.Min(gain, 4));
            }
        }

        private double Voltage(uint mux, bool negative)
        {
            if(negative)
            {
                if(mux < InputPins.Length && mux < 8)
                {
                    return port.GetPinVoltage(InputPins[mux]);
                }
                return 0;
            }
            if(mux < InputPins.Length)
            {
                return port.GetPinVoltage(InputPins[mux]);
            }
            switch(mux)
            {
            case 0x18:
                return 0.688 + 0.00216 * (Temperature - 25);
            case 0x19:
                return 1.1;
            case 0x1A:
                return 1.2 / 4;
            case 0x1B:
                return supply / 4;
            case 0x1C:
                return Dac?.OutputVoltage ?? 0;
            default:
                return 0;
            }
        }

        private void Start()
        {
            if(!Enabled || converting)
            {
                return;
            }
            converting = true;
            var prescaler = 4L << (int)controlB.Field(8, 3);
            var clock = Math.Max(gclk.ChannelFrequency(clockChannel) / prescaler, 1);
            var samples = 1 << (int)Math.Min(averaging.Field(0, 4), 10);
            var cycles = samples * (Resolution / 2 + 1 + 1);
            machine.ScheduleAction(TimeInterval.FromMicroseconds((ulong)Math.Max(1, cycles * 1000000L / clock)), _ => Complete());
        }

        private void Complete()
        {
            converting = false;
            if(!Enabled)
            {
                return;
            }
            var muxPosition = input.Field(0, 5) + (uint)scanIndex;
            var muxNegative = input.Field(8, 5);
            var differential = controlB.Bit(0);
            var volts = Voltage(muxPosition, false) - (differential ? Voltage(muxNegative, true) : 0);
            var bits = Resolution;
            var full = (1 << bits) - 1;
            var scale = differential ? (1 << (bits - 1)) : (1 << bits);
            var code = (long)Math.Floor(volts * Gain / ReferenceVoltage * scale);
            code = differential ? Math.Max(Math.Min(code, scale - 1), -scale) : Math.Max(Math.Min(code, full), 0);
            long value = code;
            if(controlB.Field(4, 2) == 1)
            {
                // 16-bit: averaging of SAMPLENUM samples, right shift by ADJRES (automatic above 16 samples)
                var samples = 1L << (int)Math.Min(averaging.Field(0, 4), 10);
                value = code * samples;
                var shift = (int)averaging.Field(4, 3);
                if(samples > 16)
                {
                    shift = Math.Max(shift, (int)Math.Log(samples, 2) - 4);
                }
                value >>= shift;
                bits = 16;
            }
            if(controlB.Bit(3))
            {
                // offset (signed 12-bit) and gain (1.11 fixed point) correction
                var offset = (long)((offsetCorrection.Value & 0x800) != 0 ? (int)offsetCorrection.Value - 0x1000 : (int)offsetCorrection.Value);
                value = (value - offset) * (gainCorrection.Value == 0 ? 2048 : gainCorrection.Value) / 2048;
            }
            if(controlB.Bit(1))
            {
                value <<= 16 - bits;
            }
            if((flags & 1) != 0)
            {
                flags |= 2;   // OVERRUN
            }
            result = (uint)(value & 0xFFFF);
            flags |= 1;
            if(eventControl.Bit(4))
            {
                evsys?.Generate(37);
            }
            if(WindowMatch(differential ? (int)(short)result : (int)result, differential))
            {
                flags |= 4;
                if(eventControl.Bit(5))
                {
                    evsys?.Generate(38);
                }
            }
            var scan = (int)input.Field(16, 4);
            scanIndex = scan == 0 ? 0 : (scanIndex + 1) % (scan + 1);
            UpdateInterrupts();
            UpdateDma();
            MaybeFreeRun();
        }

        private bool WindowMatch(int value, bool signed)
        {
            var lower = signed ? (int)(short)windowLower.Value : (int)windowLower.Value;
            var upper = signed ? (int)(short)windowUpper.Value : (int)windowUpper.Value;
            switch(window.Field(0, 3))
            {
            case 1:
                return value > lower;
            case 2:
                return value < upper;
            case 3:
                return value > lower && value < upper;
            case 4:
                return value < lower || value > upper;
            default:
                return false;
            }
        }

        private void MaybeFreeRun()
        {
            if(Enabled && controlB.Bit(2))
            {
                Start();
            }
        }

        private void UpdateDma()
        {
            dmac?.TriggerChanged(dmaTrigger);
        }

        private uint flags;
        private uint result;
        private int scanIndex;
        private bool converting;
        private readonly Store control;
        private readonly Store reference;
        private readonly Store averaging;
        private readonly Store controlB;
        private readonly Store window;
        private readonly Store input;
        private readonly Store eventControl;
        private readonly Store interruptEnable;
        private readonly Store windowLower;
        private readonly Store windowUpper;
        private readonly Store gainCorrection;
        private readonly Store offsetCorrection;
        private readonly SAMD1x_PORT port;
        private readonly SAMD1x_GCLK gclk;
        private readonly int clockChannel;
        private readonly double supply;
        private readonly SAMD1x_EVSYS evsys;
        private readonly SAMD1x_DMAC dmac;
        private readonly int dmaTrigger;

        // AIN0-9
        private static readonly int[] InputPins = { 2, 3, 4, 5, 6, 7, 14, 15, 10, 11 };
    }

    /// <summary>
    /// DAC of the SAM D09/D10/D11 (DS40001707 chapter 33): 10-bit, references INT1V (1.0 V), AVCC, VREFP.
    /// DATA (LEFTADJ) sets the output at once; the START event loads DATABUF (EMPTY flag and event, DMA trigger,
    /// UNDERRUN when the buffer was empty). With CTRLB.EOEN the output drives PA02 (<c>port</c> voltage);
    /// <see cref="OutputVoltage"/> reads it, and the ADC and AC can use it.
    /// </summary>
    public class SAMD1x_DAC : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_DAC(IMachine machine, SAMD1x_PORT port = null, double supply = 3.3, SAMD1x_EVSYS evsys = null,
            SAMD1x_DMAC dmac = null, int dmaTrigger = 19, SAMD1x_ADC adc = null) : base(machine, 0x10)
        {
            this.port = port;
            this.supply = supply;
            this.evsys = evsys;
            this.dmac = dmac;
            this.dmaTrigger = dmaTrigger;
            if(adc != null)
            {
                adc.Dac = this;
            }
            IRQ = new GPIO();
            control = DefineStore(0x0, 1, 0x07, 0, (_, value) =>
            {
                if((value & 1) != 0)
                {
                    Reset();
                }
                Output();
            }, "CTRLA");
            controlB = DefineStore(0x1, 1, 0xDF, 0, (_, __) => Output(), "CTRLB");
            eventControl = DefineStore(0x2, 1, 0x03, name: "EVCTRL");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x4, 0x5, 0x6, 1, interruptEnable, () => flags, value => { flags &= ~value; UpdateDma(); });
            Define(0x7, 1, () => 0, (_, __) => { }, "STATUS");
            Define(0x8, 2, () => data, (value, mask) => { data = (data & ~mask) | (value & mask); Output(); }, "DATA");
            Define(0xC, 2, () => buffer, (value, mask) =>
            {
                buffer = (buffer & ~mask) | (value & mask);
                bufferFull = true;
                flags &= ~2u;
                UpdateInterrupts();
                UpdateDma();
            }, "DATABUF");
            evsys?.RegisterUser(16, OnStart);
            dmac?.RegisterTrigger(dmaTrigger, () => Enabled && (flags & 2) != 0);
        }

        public override void Reset()
        {
            base.Reset();
            data = 0;
            buffer = 0;
            bufferFull = false;
            flags = 2;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        public event Action OutputChanged;

        public double OutputVoltage
        {
            get
            {
                if(!Enabled)
                {
                    return 0;
                }
                var code = controlB.Bit(2) ? (data >> 6) & 0x3FF : data & 0x3FF;
                double reference;
                switch(controlB.Field(6, 2))
                {
                case 0:
                    reference = 1.0;
                    break;
                default:
                    reference = supply;
                    break;
                }
                return code * reference / 1024.0;
            }
        }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((flags & interruptEnable.Value) != 0);
        }

        private bool Enabled => control.Bit(1);

        private void OnStart()
        {
            if(!eventControl.Bit(0) || !Enabled)
            {
                return;
            }
            if(!bufferFull)
            {
                flags |= 1;   // UNDERRUN
            }
            else
            {
                data = buffer;
                bufferFull = false;
            }
            flags |= 2;   // EMPTY
            if(eventControl.Bit(1))
            {
                evsys?.Generate(42);
            }
            Output();
            UpdateInterrupts();
            UpdateDma();
        }

        private void Output()
        {
            var volts = OutputVoltage;
            if(controlB.Bit(0))
            {
                port?.SetPinVoltage(2, volts);
            }
            if(Math.Abs(volts - lastVoltage) > 1e-9)
            {
                lastVoltage = volts;
                this.Log(LogLevel.Debug, "Output {0:F4} V", volts);
                OutputChanged?.Invoke();
            }
        }

        private void UpdateDma()
        {
            dmac?.TriggerChanged(dmaTrigger);
        }

        private uint data;
        private uint buffer;
        private bool bufferFull;
        private uint flags = 2;
        private double lastVoltage;
        private readonly Store control;
        private readonly Store controlB;
        private readonly Store eventControl;
        private readonly Store interruptEnable;
        private readonly SAMD1x_PORT port;
        private readonly double supply;
        private readonly SAMD1x_EVSYS evsys;
        private readonly SAMD1x_DMAC dmac;
        private readonly int dmaTrigger;
    }

    /// <summary>
    /// AC of the SAM D09/D10/D11 (DS40001707 chapter 32): two comparators and a window.
    /// <list type="bullet">
    /// <item>COMPCTRLn: MUXPOS AIN0-3 (PA04-PA07), MUXNEG AIN0-3, GND, VSCALE (VDD x (SCALERn + 1) / 64),
    /// bandgap (1.1 V), DAC; SWAP, HYST (ignored), SINGLE (CTRLB.STARTn or the COMPEIn event start one
    /// comparison) or continuous (follows the pin voltages).</item>
    /// <item>STATUSA/STATUSC: STATEn and the window state (WSTATE above / inside / below); STATUSB READY.
    /// INTSEL toggle / rising / falling / end of comparison sets COMPn; WINCTRL.WINTSEL sets WIN0. Events
    /// COMP0, COMP1, WIN0. Outputs 0/1 are CMP0/CMP1 (COMPCTRL.OUT asynchronous or synchronous).</item>
    /// </list>
    /// </summary>
    public class SAMD1x_AC : SAMD1x_Peripheral, INumberedGPIOOutput, IKnownSize
    {
        public SAMD1x_AC(IMachine machine, SAMD1x_PORT port, double supply = 3.3, SAMD1x_EVSYS evsys = null, SAMD1x_DAC dac = null) : base(machine, 0x30)
        {
            this.port = port;
            this.supply = supply;
            this.evsys = evsys;
            this.dac = dac;
            IRQ = new GPIO();
            Connections = new ReadOnlyDictionary<int, IGPIO>(new Dictionary<int, IGPIO> { { 0, new GPIO() }, { 1, new GPIO() } });
            control = DefineStore(0x00, 1, 0x87, 0, (_, value) =>
            {
                if((value & 1) != 0)
                {
                    Reset();
                }
                Evaluate(-1);
            }, "CTRLA");
            Define(0x01, 1, () => 0, (value, mask) =>
            {
                for(var i = 0; i < 2; i++)
                {
                    if((value & mask & (1u << i)) != 0)
                    {
                        Evaluate(i);
                    }
                }
            }, "CTRLB");
            eventControl = DefineStore(0x02, 2, 0x0313, name: "EVCTRL");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x04, 0x05, 0x06, 1, interruptEnable, () => flags, value => flags &= ~value);
            Define(0x08, 1, () => StatusA, (_, __) => { }, "STATUSA");
            Define(0x09, 1, () => (Enabled && compareControl[0].Bit(0) ? 1u : 0) | (Enabled && compareControl[1].Bit(0) ? 2u : 0), (_, __) => { }, "STATUSB");
            Define(0x0A, 1, () => StatusA, (_, __) => { }, "STATUSC");
            windowControl = DefineStore(0x0C, 1, 0x07, 0, (_, __) => Evaluate(-1), "WINCTRL");
            compareControl[0] = DefineStore(0x10, 4, 0x0703_BF6F, 0, (_, __) => Evaluate(-1), "COMPCTRL0");
            compareControl[1] = DefineStore(0x14, 4, 0x0703_BF6F, 0, (_, __) => Evaluate(-1), "COMPCTRL1");
            scaler[0] = DefineStore(0x20, 1, 0x3F, 0, (_, __) => Evaluate(-1), "SCALER0");
            scaler[1] = DefineStore(0x21, 1, 0x3F, 0, (_, __) => Evaluate(-1), "SCALER1");
            port.VoltageChanged += _ => Evaluate(-1);
            if(dac != null)
            {
                dac.OutputChanged += () => Evaluate(-1);
            }
            evsys?.RegisterUser(14, () => { if(eventControl.Bit(8)) { Evaluate(0); } });
            evsys?.RegisterUser(15, () => { if(eventControl.Bit(9)) { Evaluate(1); } });
        }

        public override void Reset()
        {
            base.Reset();
            flags = 0;
            state[0] = state[1] = false;
            windowState = 0;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((flags & interruptEnable.Value) != 0);
        }

        private bool Enabled => control.Bit(1);

        private uint StatusA => (state[0] ? 1u : 0) | (state[1] ? 2u : 0) | ((uint)windowState << 4);

        private double Input(int comparator, uint mux, bool positive)
        {
            if(positive || mux < 4)
            {
                return port.GetPinVoltage(4 + (int)(mux & 3));
            }
            switch(mux)
            {
            case 4:
                return 0;
            case 5:
                return supply * (scaler[comparator].Value + 1) / 64.0;
            case 6:
                return 1.1;
            default:
                return dac?.OutputVoltage ?? 0;
            }
        }

        /// <summary>Compares: <paramref name="started"/> is a single-shot comparator started now, -1 a change of inputs.</summary>
        private void Evaluate(int started)
        {
            if(!Enabled)
            {
                return;
            }
            for(var i = 0; i < 2; i++)
            {
                var c = compareControl[i];
                if(!c.Bit(0))
                {
                    continue;
                }
                var single = c.Bit(1);
                if(single && started != i)
                {
                    continue;
                }
                var plus = Input(i, c.Field(12, 2), true);
                var minus = Input(i, c.Field(8, 3), false);
                var result = plus > minus;
                if(c.Bit(15))
                {
                    result = !result;
                }
                var previous = state[i];
                state[i] = result;
                bool interrupt;
                switch(c.Field(5, 2))
                {
                case 0:
                    interrupt = result != previous;
                    break;
                case 1:
                    interrupt = result && !previous;
                    break;
                case 2:
                    interrupt = !result && previous;
                    break;
                default:
                    interrupt = single;
                    break;
                }
                if(interrupt)
                {
                    flags |= 1u << i;
                    if(eventControl.Bit(i))
                    {
                        evsys?.Generate(39 + i);
                    }
                }
                if(c.Field(16, 2) != 0)
                {
                    Connections[i].Set(result);
                }
            }
            if(windowControl.Bit(0))
            {
                // above: both above; inside: between; below
                var previous = windowState;
                windowState = state[0] && state[1] ? 0 : (!state[0] && !state[1] ? 2 : 1);
                var inside = windowState == 1;
                bool interrupt;
                switch(windowControl.Field(1, 2))
                {
                case 0:
                    interrupt = windowState == 0 && previous != 0;
                    break;
                case 1:
                    interrupt = inside && previous != 1;
                    break;
                case 2:
                    interrupt = windowState == 2 && previous != 2;
                    break;
                default:
                    interrupt = (previous == 1) != inside;
                    break;
                }
                if(interrupt && previous != windowState)
                {
                    flags |= 0x10;
                    if(eventControl.Bit(4))
                    {
                        evsys?.Generate(41);
                    }
                }
            }
            UpdateInterrupts();
        }

        private uint flags;
        private int windowState;
        private readonly bool[] state = new bool[2];
        private readonly Store control;
        private readonly Store eventControl;
        private readonly Store interruptEnable;
        private readonly Store windowControl;
        private readonly Store[] compareControl = new Store[2];
        private readonly Store[] scaler = new Store[2];
        private readonly SAMD1x_PORT port;
        private readonly double supply;
        private readonly SAMD1x_EVSYS evsys;
        private readonly SAMD1x_DAC dac;
    }
}
