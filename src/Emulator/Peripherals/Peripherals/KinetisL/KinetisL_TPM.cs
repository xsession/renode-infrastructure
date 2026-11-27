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
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Miscellaneous;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    /// <summary>
    /// Timer/PWM Module of the Kinetis L family (KL05 RM chapter 31): an up-counter (or up-down with CPWMS) on the
    /// SIM's TPM clock through the prescaler (SC.PS), MOD, overflow flag TOF/TOIE and up to six channels. Output
    /// compare and edge/center-aligned PWM channels drive outputs 0-5 (a PWM output is high for its duty cycle;
    /// it reports the level over the larger part of the period, and <see cref="DutyCycle"/> gives the exact
    /// fraction). Channel flags (CHF) are set on each match, at most once per period. <c>IRQ</c> is the one TPM
    /// interrupt.
    /// </summary>
    public class KinetisL_TPM : BasicDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public KinetisL_TPM(IMachine machine, KinetisL_SIM sim = null, int numberOfChannels = 6, long frequency = 48000000) : base(machine)
        {
            this.sim = sim;
            this.frequency = frequency;
            this.numberOfChannels = numberOfChannels;
            IRQ = new GPIO();
            OverflowDmaRequest = new GPIO();
            var outputs = new Dictionary<int, IGPIO>();
            for(var i = 0; i < numberOfChannels; i++)
            {
                outputs[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(outputs);
            channelControl = new IValueRegisterField[numberOfChannels];
            channelValue = new IValueRegisterField[numberOfChannels];
            channelFlag = new bool[numberOfChannels];
            timer = new LimitTimer(machine.ClockSource, 1, this, "tpm", limit: 0x10000, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += OnOverflow;
            if(sim != null)
            {
                sim.ClocksChanged += UpdateTimer;
            }
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            timer.Reset();
            Array.Clear(channelFlag, 0, channelFlag.Length);
            IRQ.Unset();
            UpdateOutputs();
        }

        /// <summary>The PWM duty cycle (0..1) of a channel in edge- or center-aligned PWM mode, else 0.</summary>
        public double DutyCycle(int channel)
        {
            if(channel < 0 || channel >= numberOfChannels || !IsPwm(channel))
            {
                return 0;
            }
            var period = (double)modulo.Value + 1;
            var duty = Math.Min((double)channelValue[channel].Value, period) / period;
            // ELSA set (low-true pulses) inverts the output
            return (channelControl[channel].Value & 0x4) != 0 && (channelControl[channel].Value & 0x8) == 0 ? 1 - duty : duty;
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        /// <summary>DMA request on overflow (SC.DMA), a pulse per overflow.</summary>
        public GPIO OverflowDmaRequest { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        private long InputFrequency => sim?.TpmClock ?? frequency;

        private bool IsPwm(int channel)
        {
            var control = channelControl[channel].Value;
            var msb = (control & 0x20) != 0;
            var elsx = (control >> 2) & 0x3;
            // edge-aligned PWM: MSB = 1 and ELSx != 0; center-aligned: CPWMS with ELSx != 0
            return elsx != 0 && (msb || centerAligned.Value);
        }

        private void UpdateTimer()
        {
            var input = InputFrequency;
            var running = clockMode.Value != 0 && input > 0;
            if(running)
            {
                timer.Frequency = (ulong)Math.Max(1, input >> (int)prescaler.Value);
            }
            timer.Limit = (ulong)modulo.Value + 1;
            timer.Enabled = running;
            UpdateOutputs();
        }

        private void OnOverflow()
        {
            overflowFlag.Value = true;
            if(overflowDma.Value)
            {
                OverflowDmaRequest.Blink();
            }
            // every channel whose value is inside the period matched once during it
            for(var i = 0; i < numberOfChannels; i++)
            {
                var control = channelControl[i].Value;
                var mode = (control >> 2) & 0xF;
                if(mode != 0 && channelValue[i].Value <= modulo.Value)
                {
                    channelFlag[i] = true;
                }
            }
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            var irq = overflowInterruptEnable.Value && overflowFlag.Value;
            for(var i = 0; i < numberOfChannels; i++)
            {
                irq |= channelFlag[i] && (channelControl[i].Value & 0x40) != 0;
            }
            IRQ.Set(irq);
        }

        private void UpdateOutputs()
        {
            for(var i = 0; i < numberOfChannels; i++)
            {
                if(clockMode.Value == 0 || !IsPwm(i))
                {
                    continue;
                }
                Connections[i].Set(DutyCycle(i) >= 0.5);
            }
        }

        private void DefineRegisters()
        {
            Registers.StatusControl.Define(this)
                .WithValueField(0, 3, out prescaler, name: "PS")
                .WithValueField(3, 2, out clockMode, name: "CMOD")
                .WithFlag(5, out centerAligned, name: "CPWMS")
                .WithFlag(6, out overflowInterruptEnable, name: "TOIE")
                .WithFlag(7, out overflowFlag, FieldMode.Read | FieldMode.WriteOneToClear, name: "TOF")
                .WithFlag(8, out overflowDma, name: "DMA")
                .WithReservedBits(9, 23)
                .WithWriteCallback((_, __) =>
                {
                    UpdateTimer();
                    UpdateInterrupt();
                });
            Registers.Counter.Define(this)
                .WithValueField(0, 16, valueProviderCallback: _ => timer.Enabled ? timer.Value & 0xFFFF : 0,
                    writeCallback: (_, __) => timer.Value = 0, name: "COUNT")
                .WithReservedBits(16, 16);
            Registers.Modulo.Define(this, 0xFFFF)
                .WithValueField(0, 16, out modulo, writeCallback: (_, __) => UpdateTimer(), name: "MOD")
                .WithReservedBits(16, 16);
            for(var i = 0; i < numberOfChannels; i++)
            {
                var channel = i;
                RegistersCollection.DefineRegister(0xC + 8 * channel)
                    .WithValueField(0, 7, out channelControl[channel], name: "C" + channel + "SC")
                    .WithFlag(7, FieldMode.Read | FieldMode.WriteOneToClear, valueProviderCallback: _ => channelFlag[channel], writeCallback: (_, val) =>
                    {
                        if(val)
                        {
                            channelFlag[channel] = false;
                        }
                    }, name: "CHF")
                    .WithReservedBits(8, 24)
                    .WithWriteCallback((_, __) =>
                    {
                        UpdateOutputs();
                        UpdateInterrupt();
                    });
                RegistersCollection.DefineRegister(0x10 + 8 * channel)
                    .WithValueField(0, 16, out channelValue[channel], writeCallback: (_, __) => UpdateOutputs(), name: "C" + channel + "V")
                    .WithReservedBits(16, 16);
            }
            Registers.CaptureCompareStatus.Define(this)
                .WithValueField(0, numberOfChannels, valueProviderCallback: _ =>
                {
                    ulong result = 0;
                    for(var i = 0; i < numberOfChannels; i++)
                    {
                        result |= channelFlag[i] ? 1UL << i : 0;
                    }
                    return result;
                }, writeCallback: (_, val) =>
                {
                    for(var i = 0; i < numberOfChannels; i++)
                    {
                        if((val & (1UL << i)) != 0)
                        {
                            channelFlag[i] = false;
                        }
                    }
                }, name: "CHnF")
                .WithReservedBits(numberOfChannels, 8 - numberOfChannels)
                .WithFlag(8, FieldMode.Read | FieldMode.WriteOneToClear, valueProviderCallback: _ => overflowFlag.Value, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        overflowFlag.Value = false;
                    }
                }, name: "TOF")
                .WithReservedBits(9, 23)
                .WithWriteCallback((_, __) => UpdateInterrupt());
            Registers.Configuration.Define(this)
                .WithValueField(0, 32, name: "CONF");
        }

        private IValueRegisterField prescaler;
        private IValueRegisterField clockMode;
        private IFlagRegisterField centerAligned;
        private IFlagRegisterField overflowInterruptEnable;
        private IFlagRegisterField overflowFlag;
        private IFlagRegisterField overflowDma;
        private IValueRegisterField modulo;

        private readonly IValueRegisterField[] channelControl;
        private readonly IValueRegisterField[] channelValue;
        private readonly bool[] channelFlag;
        private readonly LimitTimer timer;
        private readonly KinetisL_SIM sim;
        private readonly long frequency;
        private readonly int numberOfChannels;

        private enum Registers
        {
            StatusControl = 0x0,
            Counter = 0x4,
            Modulo = 0x8,
            CaptureCompareStatus = 0x50,
            Configuration = 0x84,
        }
    }
}
