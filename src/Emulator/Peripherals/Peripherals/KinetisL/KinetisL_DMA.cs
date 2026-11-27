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
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.DMA
{
    /// <summary>
    /// DMA controller of the Kinetis L family (KL05 RM chapter 23), four channels of SAR/DAR/DSR_BCR/DCR at 0x100.
    /// <list type="bullet">
    /// <item>A channel moves BCR bytes in units of max(SSIZE, DSIZE) (8/16/32-bit). SINC/DINC increment the
    /// addresses, and SMOD/DMOD keep them inside a 16 B..256 KB circular buffer.</item>
    /// <item>DCR.START starts a channel by software. A peripheral request (ERQ, routed by
    /// <see cref="KinetisL_DMAMUX"/>) moves one unit with cycle steal (CS), or the whole block without it. A
    /// level request (UART, SPI, ADC) keeps moving units while it stays high.</item>
    /// <item>At BCR = 0: DONE, D_REQ clears ERQ, EINT raises the channel's interrupt (outputs 0-3).</item>
    /// <item>Channel linking (LINKCC/LCH1/LCH2) starts the linked channel.</item>
    /// <item>A reserved size or a BCR above 0xFFFFF sets CE.</item>
    /// </list>
    /// </summary>
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class KinetisL_DMA : BasicDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public KinetisL_DMA(IMachine machine) : base(machine)
        {
            var irqs = new Dictionary<int, IGPIO>();
            channels = new Channel[NumberOfChannels];
            for(var i = 0; i < NumberOfChannels; i++)
            {
                irqs[i] = new GPIO();
                channels[i] = new Channel(this, i, irqs[i]);
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(irqs);
            DefineRegisters();
        }

        public override void Reset()
        {
            base.Reset();
            foreach(var channel in channels)
            {
                channel.Reset();
            }
        }

        /// <summary>A peripheral request reached channel <paramref name="channel"/> through the DMAMUX.</summary>
        public void Request(int channel, Func<bool> stillRequesting)
        {
            if(channel >= 0 && channel < NumberOfChannels)
            {
                channels[channel].PeripheralRequest(stillRequesting);
            }
        }

        public bool RequestsEnabled(int channel) => channel >= 0 && channel < NumberOfChannels && channels[channel].RequestEnable;

        public long Size => 0x200;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        private void DefineRegisters()
        {
            for(var i = 0; i < NumberOfChannels; i++)
            {
                channels[i].DefineRegisters(RegistersCollection, 0x100 + 0x10 * i);
            }
        }

        private readonly Channel[] channels;

        private const int NumberOfChannels = 4;

        private class Channel
        {
            public Channel(KinetisL_DMA parent, int index, IGPIO irq)
            {
                this.parent = parent;
                this.index = index;
                this.irq = irq;
            }

            public void Reset()
            {
                busy = false;
                done = false;
                configError = false;
                irq.Unset();
            }

            public bool RequestEnable => requestEnable.Value;

            public void DefineRegisters(DoubleWordRegisterCollection registers, long offset)
            {
                registers.DefineRegister(offset)
                    .WithValueField(0, 32, out sourceAddress, name: "SAR" + index);
                registers.DefineRegister(offset + 4)
                    .WithValueField(0, 32, out destinationAddress, name: "DAR" + index);
                registers.DefineRegister(offset + 8)
                    .WithValueField(0, 24, out byteCount, writeCallback: (_, val) =>
                    {
                        if(val > 0xFFFFF)
                        {
                            configError = true;
                        }
                    }, name: "BCR")
                    .WithFlag(24, FieldMode.Read | FieldMode.WriteOneToClear, valueProviderCallback: _ => done, writeCallback: (_, val) =>
                    {
                        if(val)
                        {
                            // writing DONE clears it and the error flags
                            done = false;
                            configError = false;
                            UpdateInterrupt();
                        }
                    }, name: "DONE")
                    .WithFlag(25, FieldMode.Read, valueProviderCallback: _ => busy, name: "BSY")
                    .WithFlag(26, FieldMode.Read, valueProviderCallback: _ => parent.Requesting(index), name: "REQ")
                    .WithReservedBits(27, 1)
                    .WithFlag(28, FieldMode.Read, valueProviderCallback: _ => false, name: "BED")
                    .WithFlag(29, FieldMode.Read, valueProviderCallback: _ => false, name: "BES")
                    .WithFlag(30, FieldMode.Read, valueProviderCallback: _ => configError, name: "CE")
                    .WithReservedBits(31, 1);
                registers.DefineRegister(offset + 12)
                    .WithValueField(0, 2, out link2, name: "LCH2")
                    .WithValueField(2, 2, out link1, name: "LCH1")
                    .WithValueField(4, 2, out linkControl, name: "LINKCC")
                    .WithReservedBits(6, 1)
                    .WithFlag(7, out disableRequest, name: "D_REQ")
                    .WithValueField(8, 4, out destinationModulo, name: "DMOD")
                    .WithValueField(12, 4, out sourceModulo, name: "SMOD")
                    .WithFlag(16, FieldMode.Write, writeCallback: (_, val) =>
                    {
                        if(val)
                        {
                            Start();
                        }
                    }, name: "START")
                    .WithValueField(17, 2, out destinationSize, name: "DSIZE")
                    .WithFlag(19, out destinationIncrement, name: "DINC")
                    .WithValueField(20, 2, out sourceSize, name: "SSIZE")
                    .WithFlag(22, out sourceIncrement, name: "SINC")
                    .WithFlag(23, name: "EADREQ")
                    .WithReservedBits(24, 4)
                    .WithFlag(28, name: "AA")
                    .WithFlag(29, out cycleSteal, name: "CS")
                    .WithFlag(30, out requestEnable, writeCallback: (_, val) =>
                    {
                        if(val)
                        {
                            // an always-enabled source (DMAMUX 60-63) or a pending level request starts at once
                            parent.OnRequestEnabled(index);
                        }
                    }, name: "ERQ")
                    .WithFlag(31, out interruptEnable, writeCallback: (_, __) => UpdateInterrupt(), name: "EINT");
            }

            public void PeripheralRequest(Func<bool> stillRequesting)
            {
                if(!requestEnable.Value || done || configError)
                {
                    return;
                }
                if(!cycleSteal.Value)
                {
                    RunBlock();
                    return;
                }
                // one unit per request; a level request keeps going while it stays high
                do
                {
                    if(!TransferUnit())
                    {
                        break;
                    }
                }
                while(requestEnable.Value && !done && stillRequesting != null && stillRequesting());
            }

            private void Start()
            {
                if(cycleSteal.Value)
                {
                    TransferUnit();
                }
                else
                {
                    RunBlock();
                }
            }

            private void RunBlock()
            {
                while(!done && !configError && TransferUnit())
                {
                }
            }

            private static int SizeBytes(ulong code) => code == 0 ? 4 : code == 1 ? 1 : code == 2 ? 2 : 0;

            private ulong Wrap(ulong address, ulong start, ulong modulo)
            {
                if(modulo == 0)
                {
                    return address;
                }
                // 1 -> 16 B, 2 -> 32 B ... 15 -> 256 KB circular buffer, aligned to its size
                var size = 1UL << (int)(modulo + 3);
                return (start & ~(size - 1)) | (address & (size - 1));
            }

            /// <summary>Moves one unit; false when nothing could be moved.</summary>
            private bool TransferUnit()
            {
                var sourceBytes = SizeBytes(sourceSize.Value);
                var destinationBytes = SizeBytes(destinationSize.Value);
                if(sourceBytes == 0 || destinationBytes == 0 || byteCount.Value > 0xFFFFF)
                {
                    configError = true;
                    UpdateInterrupt();
                    return false;
                }
                if(byteCount.Value == 0)
                {
                    return false;
                }
                busy = true;
                var unit = Math.Max(sourceBytes, destinationBytes);
                var source = sourceAddress.Value;
                var destination = destinationAddress.Value;
                var data = new byte[unit];
                for(var i = 0; i < unit; i += sourceBytes)
                {
                    var value = Read(source, sourceBytes);
                    for(var b = 0; b < sourceBytes; b++)
                    {
                        data[i + b] = (byte)(value >> (8 * b));
                    }
                    if(sourceIncrement.Value)
                    {
                        source = Wrap(source + (ulong)sourceBytes, sourceAddress.Value, sourceModulo.Value);
                    }
                }
                for(var i = 0; i < unit; i += destinationBytes)
                {
                    ulong value = 0;
                    for(var b = 0; b < destinationBytes; b++)
                    {
                        value |= (ulong)data[i + b] << (8 * b);
                    }
                    Write(destination, destinationBytes, value);
                    if(destinationIncrement.Value)
                    {
                        destination = Wrap(destination + (ulong)destinationBytes, destinationAddress.Value, destinationModulo.Value);
                    }
                }
                sourceAddress.Value = source;
                destinationAddress.Value = destination;
                byteCount.Value = byteCount.Value >= (ulong)unit ? byteCount.Value - (ulong)unit : 0;
                busy = false;
                var finished = byteCount.Value == 0;
                if(finished)
                {
                    done = true;
                    if(disableRequest.Value)
                    {
                        requestEnable.Value = false;
                    }
                    UpdateInterrupt();
                }
                Link(finished);
                return true;
            }

            private void Link(bool finished)
            {
                // LINKCC 1: LCH1 after each cycle-steal unit, LCH2 at the end; 2: LCH1 after each unit; 3: LCH1 at the end
                switch(linkControl.Value)
                {
                case 1:
                    if(finished)
                    {
                        parent.channels[link2.Value].Start();
                    }
                    else if(cycleSteal.Value)
                    {
                        parent.channels[link1.Value].Start();
                    }
                    break;
                case 2:
                    parent.channels[link1.Value].Start();
                    break;
                case 3:
                    if(finished)
                    {
                        parent.channels[link1.Value].Start();
                    }
                    break;
                }
            }

            private ulong Read(ulong address, int size)
            {
                switch(size)
                {
                case 1:
                    return parent.sysbus.ReadByte(address, parent);
                case 2:
                    return parent.sysbus.ReadWord(address, parent);
                default:
                    return parent.sysbus.ReadDoubleWord(address, parent);
                }
            }

            private void Write(ulong address, int size, ulong value)
            {
                switch(size)
                {
                case 1:
                    parent.sysbus.WriteByte(address, (byte)value, parent);
                    break;
                case 2:
                    parent.sysbus.WriteWord(address, (ushort)value, parent);
                    break;
                default:
                    parent.sysbus.WriteDoubleWord(address, (uint)value, parent);
                    break;
                }
            }

            private void UpdateInterrupt()
            {
                irq.Set(interruptEnable.Value && (done || configError));
            }

            private bool busy;
            private bool done;
            private bool configError;

            private IValueRegisterField sourceAddress;
            private IValueRegisterField destinationAddress;
            private IValueRegisterField byteCount;
            private IValueRegisterField link1;
            private IValueRegisterField link2;
            private IValueRegisterField linkControl;
            private IFlagRegisterField disableRequest;
            private IValueRegisterField destinationModulo;
            private IValueRegisterField sourceModulo;
            private IValueRegisterField destinationSize;
            private IFlagRegisterField destinationIncrement;
            private IValueRegisterField sourceSize;
            private IFlagRegisterField sourceIncrement;
            private IFlagRegisterField cycleSteal;
            private IFlagRegisterField requestEnable;
            private IFlagRegisterField interruptEnable;

            private readonly KinetisL_DMA parent;
            private readonly int index;
            private readonly IGPIO irq;
        }

        // set by the DMAMUX: whether channel n's source requests now, and the hook for newly enabled requests
        internal Func<int, bool> RequestLevel { get; set; }

        internal Action<int> RequestEnabled { get; set; }

        private bool Requesting(int channel) => RequestLevel?.Invoke(channel) ?? false;

        private void OnRequestEnabled(int channel) => RequestEnabled?.Invoke(channel);
    }

    /// <summary>
    /// DMA channel multiplexer of the Kinetis L family (KL05 RM chapter 22): CHCFG0-3 (ENBL, TRIG, SOURCE) route
    /// the request inputs (input n = DMA source n, KL05 RM table 3-20: 2/3 UART0 RX/TX, 16/17 SPI0 RX/TX, 40 ADC0,
    /// 42 CMP0, 45 DAC0, 49/50 PORTA/B, 54/55 TPM0/1 overflow, ...) to the DMA channels. Sources 60-63 are
    /// always enabled. TRIG (periodic triggering by the PIT) is not modelled.
    /// </summary>
    [AllowedTranslations(AllowedTranslation.WordToByte | AllowedTranslation.DoubleWordToByte)]
    public class KinetisL_DMAMUX : BasicBytePeripheral, IKnownSize, IGPIOReceiver
    {
        public KinetisL_DMAMUX(IMachine machine, KinetisL_DMA dma) : base(machine)
        {
            this.dma = dma;
            dma.RequestLevel = ChannelRequesting;
            dma.RequestEnabled = OnRequestEnabled;
            DefineRegisters();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= levels.Length)
            {
                this.Log(LogLevel.Warning, "DMA source {0} out of range", number);
                return;
            }
            var rising = value && !levels[number];
            levels[number] = value;
            if(!rising)
            {
                return;
            }
            for(var channel = 0; channel < NumberOfChannels; channel++)
            {
                if(Routes(channel, number))
                {
                    var source = number;
                    dma.Request(channel, () => levels[source]);
                }
            }
        }

        public long Size => 0x1000;

        protected override void DefineRegisters()
        {
            for(var i = 0; i < NumberOfChannels; i++)
            {
                var channel = i;
                RegistersCollection.DefineRegister(channel)
                    .WithValueField(0, 6, out source[channel], name: "SOURCE")
                    .WithFlag(6, name: "TRIG")
                    .WithFlag(7, out enable[channel], name: "ENBL")
                    .WithWriteCallback((_, __) => OnRequestEnabled(channel));
            }
        }

        private bool Routes(int channel, int number) => enable[channel].Value && (int)source[channel].Value == number;

        private bool ChannelRequesting(int channel)
        {
            if(!enable[channel].Value)
            {
                return false;
            }
            var number = (int)source[channel].Value;
            return number >= AlwaysEnabledFirst || levels[number];
        }

        private void OnRequestEnabled(int channel)
        {
            if(!enable[channel].Value || !dma.RequestsEnabled(channel))
            {
                return;
            }
            var number = (int)source[channel].Value;
            if(number >= AlwaysEnabledFirst)
            {
                dma.Request(channel, () => enable[channel].Value);
            }
            else if(levels[number])
            {
                dma.Request(channel, () => levels[number]);
            }
        }

        private readonly bool[] levels = new bool[64];
        private readonly IValueRegisterField[] source = new IValueRegisterField[NumberOfChannels];
        private readonly IFlagRegisterField[] enable = new IFlagRegisterField[NumberOfChannels];
        private readonly KinetisL_DMA dma;

        private const int NumberOfChannels = 4;
        private const int AlwaysEnabledFirst = 60;
    }
}
