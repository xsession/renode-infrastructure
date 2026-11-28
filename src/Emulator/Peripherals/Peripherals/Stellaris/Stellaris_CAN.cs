//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Linq;
using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.CAN;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.CAN
{
    /// <summary>
    /// CAN controller of the TI Stellaris LM3S family (a Bosch C_CAN): 32 message objects behind the IF1 / IF2
    /// interface register sets. Connect it to a CAN hub (or to another machine's controller) as an ICAN.
    /// <list type="bullet">
    /// <item>IFn: writing CRQ.MNUM moves what CMSK selects (mask, arbitration, control, data A/B, TXRQST / NEWDAT,
    /// CLRINTPND) between the interface registers and object MNUM, in the direction of CMSK.WRNRD.</item>
    /// <item>Transmit: objects with MSGVAL, DIR and TXRQST go out one at a time, lowest number first (outside INIT),
    /// each taking its bit times on the bus (bit rate from BIT / BRPE and the controller clock, <c>clock</c>: fixed at
    /// 8 MHz on the Fury class whatever the system clock): standard
    /// or extended identifier, DLC, data; then TXRQST clears, STS.TXOK sets, INTPND when TXIE. A remote frame is sent for a receive object
    /// with TXRQST.</item>
    /// <item>Receive: the first valid receive object whose identifier matches (with MSK when UMASK) takes the frame;
    /// a FIFO is a chain of objects up to EOB, filled in order (NEWDAT marks the full ones, MSGLST an overwrite).
    /// NEWDAT, INTPND when RXIE, STS.RXOK. A remote frame matching a transmit object with RMTEN sets its TXRQST.</item>
    /// <item>INT: the lowest pending object number, or 0x8000 for a status change (STS read clears it; SIE / EIE);
    /// CTL.IE gates IRQ. TXRQ, NWDA, MSGINT, MSGVAL report the objects. TEST mode: LBACK loops frames back (SILENT
    /// keeps them off the bus); BASIC mode is not modelled. BIT, BRPE and the error counters keep their values; there
    /// are no bus errors.</item>
    /// </list>
    /// </summary>
    public class Stellaris_CAN : BasicDoubleWordPeripheral, ICAN, IKnownSize
    {
        public Stellaris_CAN(IMachine machine, long clock = 8000000) : base(machine)
        {
            this.clock = clock;
            IRQ = new GPIO();
            for(var i = 0; i < Objects; i++)
            {
                objects[i] = new MessageObject();
            }
            Registers.Control.Define(this, 0x1).WithValueField(0, 8, out control, writeCallback: (_, __) =>
            {
                if((control.Value & 1) == 0)
                {
                    TransmitPending();
                }
                UpdateInterrupt();
            }, name: "CTL").WithReservedBits(8, 24);
            Registers.Status.Define(this).WithValueField(0, 8, valueProviderCallback: _ =>
            {
                var value = status;
                // reading STS clears the status interrupt
                statusInterrupt = false;
                UpdateInterrupt();
                return value;
            }, writeCallback: (_, value) => status = (uint)value & 0x1F, name: "STS").WithReservedBits(8, 24);
            Registers.Error.Define(this).WithValueField(0, 16, FieldMode.Read, valueProviderCallback: _ => 0, name: "ERR").WithReservedBits(16, 16);
            Registers.BitTiming.Define(this, 0x2301).WithValueField(0, 16, out bitTiming, name: "BIT").WithReservedBits(16, 16);
            Registers.Interrupt.Define(this).WithValueField(0, 16, FieldMode.Read, valueProviderCallback: _ => InterruptId, name: "INT").WithReservedBits(16, 16);
            Registers.Test.Define(this).WithValueField(0, 8, out test, name: "TST").WithReservedBits(8, 24);
            Registers.Prescaler.Define(this).WithValueField(0, 4, out prescalerExtension, name: "BRPE").WithReservedBits(4, 28);
            for(var i = 0; i < 2; i++)
            {
                DefineInterface(i, 0x20 + 0x60 * i);
            }
            DefineBitmap(0x100, o => o.TransmitRequest, "TXRQ");
            DefineBitmap(0x120, o => o.NewData, "NWDA");
            DefineBitmap(0x140, o => o.InterruptPending, "MSGINT");
            DefineBitmap(0x160, o => o.Valid, "MSGVAL");
        }

        public override void Reset()
        {
            base.Reset();
            foreach(var o in objects)
            {
                o.Clear();
            }
            foreach(var i in interfaces)
            {
                i?.Clear();
            }
            status = 0;
            statusInterrupt = false;
            transmitting = false;
            transmitGeneration++;
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        [field: Transient]
        public event Action<CANMessageFrame> FrameSent;

        public void OnFrameReceived(CANMessageFrame message)
        {
            if(Initializing)
            {
                return;
            }
            Receive(message);
        }

        private bool Initializing => (control.Value & 1) != 0;

        private bool Loopback => (control.Value & 0x80) != 0 && (test.Value & 0x10) != 0;

        private bool Silent => (control.Value & 0x80) != 0 && (test.Value & 0x08) != 0;

        private uint InterruptId
        {
            get
            {
                if(statusInterrupt)
                {
                    return 0x8000;
                }
                for(var i = 0; i < Objects; i++)
                {
                    if(objects[i].InterruptPending)
                    {
                        return (uint)i + 1;
                    }
                }
                return 0;
            }
        }

        private void DefineBitmap(long offset, Func<MessageObject, bool> predicate, string name)
        {
            for(var half = 0; half < 2; half++)
            {
                var first = 16 * half;
                RegistersCollection.DefineRegister(offset + 4 * half).WithValueField(0, 16, FieldMode.Read, valueProviderCallback: _ =>
                {
                    uint bits = 0;
                    for(var i = 0; i < 16; i++)
                    {
                        bits |= predicate(objects[first + i]) ? 1u << i : 0;
                    }
                    return bits;
                }, name: name + (half + 1)).WithReservedBits(16, 16);
            }
        }

        private void DefineInterface(int index, long offset)
        {
            var i = new Interface();
            interfaces[index] = i;
            RegistersCollection.DefineRegister(offset + 0x00).WithValueField(0, 16, valueProviderCallback: _ => i.Number,
                writeCallback: (_, value) => Transfer(i, (int)(value & 0x3F)), name: "IF" + (index + 1) + "CRQ").WithReservedBits(16, 16);
            DefineInterfaceField(offset + 0x04, () => i.CommandMask, v => i.CommandMask = v, 0xFF, index, "CMSK");
            DefineInterfaceField(offset + 0x08, () => i.Mask1, v => i.Mask1 = v, 0xFFFF, index, "MSK1");
            DefineInterfaceField(offset + 0x0C, () => i.Mask2, v => i.Mask2 = v, 0xDFFF, index, "MSK2");
            DefineInterfaceField(offset + 0x10, () => i.Arbitration1, v => i.Arbitration1 = v, 0xFFFF, index, "ARB1");
            DefineInterfaceField(offset + 0x14, () => i.Arbitration2, v => i.Arbitration2 = v, 0xFFFF, index, "ARB2");
            DefineInterfaceField(offset + 0x18, () => i.MessageControl, v => i.MessageControl = v, 0xFF8F, index, "MCTL");
            for(var d = 0; d < 4; d++)
            {
                var word = d;
                DefineInterfaceField(offset + 0x1C + 4 * d, () => i.Data[word], v => i.Data[word] = v, 0xFFFF, index, "D" + d);
            }
        }

        private void DefineInterfaceField(long offset, Func<uint> get, Action<uint> set, uint mask, int index, string name)
        {
            RegistersCollection.DefineRegister(offset).WithValueField(0, 16, valueProviderCallback: _ => get(),
                writeCallback: (_, value) => set((uint)value & mask), name: "IF" + (index + 1) + name).WithReservedBits(16, 16);
        }

        /// <summary>IFn CRQ written: moves the selected parts between the interface and object <paramref name="number"/>.</summary>
        private void Transfer(Interface i, int number)
        {
            i.Number = (uint)number;
            if(number < 1 || number > Objects)
            {
                this.Log(LogLevel.Warning, "Message object {0} out of range", number);
                return;
            }
            var o = objects[number - 1];
            var mask = i.CommandMask;
            var write = (mask & 0x80) != 0;
            this.Log(LogLevel.Noisy, "IF {0} object {1}: CMSK 0x{2:X} ARB2 0x{3:X} MCTL 0x{4:X}", write ? "write" : "read", number, mask, i.Arbitration2, i.MessageControl);
            if(write)
            {
                if((mask & 0x40) != 0)
                {
                    o.Mask1 = i.Mask1;
                    o.Mask2 = i.Mask2;
                }
                if((mask & 0x20) != 0)
                {
                    o.Arbitration1 = i.Arbitration1;
                    o.Arbitration2 = i.Arbitration2;
                }
                if((mask & 0x10) != 0)
                {
                    o.MessageControl = i.MessageControl;
                }
                if((mask & 0x02) != 0)
                {
                    o.Data[0] = i.Data[0];
                    o.Data[1] = i.Data[1];
                }
                if((mask & 0x01) != 0)
                {
                    o.Data[2] = i.Data[2];
                    o.Data[3] = i.Data[3];
                }
                if((mask & 0x08) != 0)
                {
                    o.InterruptPending = false;
                }
                if((mask & 0x04) != 0)
                {
                    o.TransmitRequest = true;
                }
                TransmitPending();
            }
            else
            {
                if((mask & 0x40) != 0)
                {
                    i.Mask1 = o.Mask1;
                    i.Mask2 = o.Mask2;
                }
                if((mask & 0x20) != 0)
                {
                    i.Arbitration1 = o.Arbitration1;
                    i.Arbitration2 = o.Arbitration2;
                }
                if((mask & 0x10) != 0)
                {
                    i.MessageControl = o.MessageControl;
                }
                if((mask & 0x02) != 0)
                {
                    i.Data[0] = o.Data[0];
                    i.Data[1] = o.Data[1];
                }
                if((mask & 0x01) != 0)
                {
                    i.Data[2] = o.Data[2];
                    i.Data[3] = o.Data[3];
                }
                if((mask & 0x08) != 0)
                {
                    o.InterruptPending = false;
                }
                if((mask & 0x04) != 0)
                {
                    o.NewData = false;
                }
            }
            UpdateInterrupt();
        }

        /// <summary>Starts the next transmission (the lowest pending object) unless a frame is on the bus.</summary>
        private void TransmitPending()
        {
            if(Initializing || transmitting)
            {
                return;
            }
            for(var n = 0; n < Objects; n++)
            {
                var o = objects[n];
                if(!o.Valid || !o.TransmitRequest)
                {
                    continue;
                }
                // the frame takes its bit times on the bus: about 47 + 8 x DLC bits plus stuffing
                transmitting = true;
                var number = n;
                var bits = 47 + 8 * o.Length + (o.Extended ? 18 : 0) + (5 + 8 * o.Length) / 5;
                var generation = transmitGeneration;
                machine.ScheduleAction(TimeInterval.FromMicroseconds((ulong)Math.Max(1, Math.Round(bits * BitTimeMicroseconds))), _ =>
                {
                    if(generation == transmitGeneration)
                    {
                        transmitting = false;
                        Send(number);
                        TransmitPending();
                    }
                });
                return;
            }
        }

        /// <summary>One bit time in microseconds, from BIT / BRPE and the controller's clock.</summary>
        private double BitTimeMicroseconds
        {
            get
            {
                var prescaler = ((bitTiming.Value & 0x3F) | (prescalerExtension.Value << 6)) + 1;
                var quanta = ((bitTiming.Value >> 8) & 0xF) + 1 + ((bitTiming.Value >> 12) & 0x7) + 1 + 1;
                return prescaler * quanta * 1000000.0 / Math.Max(clock, 1);
            }
        }

        private void Send(int n)
        {
            var o = objects[n];
            if(!o.Valid || !o.TransmitRequest || Initializing)
            {
                return;
            }
            {
                o.TransmitRequest = false;
                var frame = new CANMessageFrame(o.Identifier, o.Payload, o.Extended, remoteFrame: !o.Transmit);
                this.Log(LogLevel.Debug, "Object {0} sends 0x{1:X} [{2}]", n + 1, o.Identifier, BitConverter.ToString(frame.Data));
                if(!Silent)
                {
                    FrameSent?.Invoke(frame);
                }
                if(o.Transmit)
                {
                    status |= 0x08;   // TXOK
                    if(o.TransmitInterruptEnable)
                    {
                        o.InterruptPending = true;
                    }
                    SignalStatus();
                }
                if(Loopback)
                {
                    Receive(frame);
                }
            }
            UpdateInterrupt();
        }

        private bool transmitting;
        private ulong transmitGeneration;
        private readonly IValueRegisterField bitTiming;
        private readonly IValueRegisterField prescalerExtension;
        private readonly long clock;

        private void Receive(CANMessageFrame frame)
        {
            if(frame.RemoteFrame)
            {
                // a remote frame asks a transmit object with RMTEN to send
                foreach(var o in objects.Where(o => o.Valid && o.Transmit && o.Matches(frame)))
                {
                    if(o.RemoteEnable)
                    {
                        o.TransmitRequest = true;
                    }
                }
                TransmitPending();
                return;
            }
            for(var n = 0; n < Objects; n++)
            {
                var o = objects[n];
                if(!o.Valid || o.Transmit || !o.Matches(frame))
                {
                    continue;
                }
                // part of a FIFO that is already full: try the next object of the chain
                if(o.NewData && !o.EndOfBuffer)
                {
                    continue;
                }
                if(o.NewData)
                {
                    o.MessageLost = true;
                }
                o.Store(frame);
                if(o.ReceiveInterruptEnable)
                {
                    o.InterruptPending = true;
                }
                status |= 0x10;   // RXOK
                SignalStatus();
                this.Log(LogLevel.Debug, "Object {0} received 0x{1:X} [{2}]", n + 1, frame.Id, BitConverter.ToString(frame.Data));
                break;
            }
            UpdateInterrupt();
        }

        private void SignalStatus()
        {
            // SIE: an interrupt on every TXOK / RXOK
            if((control.Value & 0x4) != 0)
            {
                statusInterrupt = true;
            }
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((control.Value & 0x2) != 0 && InterruptId != 0);
        }

        private uint status;
        private bool statusInterrupt;
        private readonly MessageObject[] objects = new MessageObject[Objects];
        private readonly Interface[] interfaces = new Interface[2];
        private readonly IValueRegisterField control;
        private readonly IValueRegisterField test;

        private const int Objects = 32;

        private class Interface
        {
            public void Clear()
            {
                Number = 1;
                CommandMask = Mask1 = Mask2 = Arbitration1 = Arbitration2 = MessageControl = 0;
                Array.Clear(Data, 0, 4);
                Mask1 = 0xFFFF;
                Mask2 = 0xFFFF;
            }

            public uint Number = 1;
            public uint CommandMask;
            public uint Mask1 = 0xFFFF;
            public uint Mask2 = 0xFFFF;
            public uint Arbitration1;
            public uint Arbitration2;
            public uint MessageControl;
            public readonly uint[] Data = new uint[4];
        }

        private class MessageObject
        {
            public void Clear()
            {
                Mask1 = Mask2 = Arbitration1 = Arbitration2 = MessageControl = 0;
                Array.Clear(Data, 0, 4);
            }

            public uint Mask1;
            public uint Mask2;
            public uint Arbitration1;
            public uint Arbitration2;
            public uint MessageControl;
            public readonly uint[] Data = new uint[4];

            public bool Valid => (Arbitration2 & 0x8000) != 0;

            public bool Extended => (Arbitration2 & 0x4000) != 0;

            public bool Transmit => (Arbitration2 & 0x2000) != 0;

            public uint Identifier => Extended ? ((Arbitration2 & 0x1FFF) << 16) | Arbitration1 : (Arbitration2 >> 2) & 0x7FF;

            public bool NewData
            {
                get => Bit(15);
                set => SetBit(15, value);
            }

            public bool MessageLost
            {
                get => Bit(14);
                set => SetBit(14, value);
            }

            public bool InterruptPending
            {
                get => Bit(13);
                set => SetBit(13, value);
            }

            public bool UseMask => Bit(12);

            public bool TransmitInterruptEnable => Bit(11);

            public bool ReceiveInterruptEnable => Bit(10);

            public bool RemoteEnable => Bit(9);

            public bool TransmitRequest
            {
                get => Bit(8);
                set => SetBit(8, value);
            }

            public bool EndOfBuffer => Bit(7);

            public int Length => (int)Math.Min(8, MessageControl & 0xF);

            public byte[] Payload
            {
                get
                {
                    var bytes = new byte[Length];
                    for(var i = 0; i < bytes.Length; i++)
                    {
                        bytes[i] = (byte)(Data[i / 2] >> (8 * (i % 2)));
                    }
                    return bytes;
                }
            }

            public bool Matches(CANMessageFrame frame)
            {
                var mask = 0xFFFFFFFFu;
                var checkExtended = true;
                if(UseMask)
                {
                    mask = Extended ? ((Mask2 & 0x1FFF) << 16) | Mask1 : (Mask2 >> 2) & 0x7FF;
                    checkExtended = (Mask2 & 0x8000) != 0;
                }
                if(checkExtended && frame.ExtendedFormat != Extended)
                {
                    return false;
                }
                var idMask = Extended ? 0x1FFFFFFFu : 0x7FFu;
                return ((frame.Id ^ Identifier) & mask & idMask) == 0;
            }

            public void Store(CANMessageFrame frame)
            {
                if(Extended || frame.ExtendedFormat)
                {
                    Arbitration1 = frame.Id & 0xFFFF;
                    Arbitration2 = (Arbitration2 & 0xE000) | ((frame.Id >> 16) & 0x1FFF);
                }
                else
                {
                    Arbitration2 = (Arbitration2 & 0xE000) | ((frame.Id & 0x7FF) << 2);
                }
                Array.Clear(Data, 0, 4);
                for(var i = 0; i < Math.Min(8, frame.Data.Length); i++)
                {
                    Data[i / 2] |= (uint)frame.Data[i] << (8 * (i % 2));
                }
                MessageControl = (MessageControl & ~0xFu) | (uint)Math.Min(8, frame.Data.Length);
                NewData = true;
            }

            private bool Bit(int bit) => (MessageControl & (1u << bit)) != 0;

            private void SetBit(int bit, bool value) => MessageControl = value ? MessageControl | (1u << bit) : MessageControl & ~(1u << bit);
        }

        private enum Registers
        {
            Control = 0x00,
            Status = 0x04,
            Error = 0x08,
            BitTiming = 0x0C,
            Interrupt = 0x10,
            Test = 0x14,
            Prescaler = 0x18,
        }
    }
}
