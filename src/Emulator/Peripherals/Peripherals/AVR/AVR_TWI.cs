//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// Classic megaAVR TWI (I2C) master: TWBR (+0), TWSR (+1), TWAR (+2), TWDR (+3), TWCR (+4), TWAMR (+5).
    /// Each START, address, data, ACK/NACK step takes its time on the bus (SCL = F_CPU / (16 + 2·TWBR·prescaler))
    /// before TWINT is set with the status code of the master transmitter/receiver state machine (0x08 START,
    /// 0x10 repeated START, 0x18/0x20 SLA+W ACK/NACK, 0x28 data ACK, 0x40/0x48 SLA+R ACK/NACK, 0x50/0x58
    /// data received with ACK/NACK, 0xF8 idle). Devices are registered at their 7-bit address; bytes written
    /// to a device are passed to it as one Write at the repeated START or STOP, and received bytes are read
    /// one at a time. An address without a device is not acknowledged. GPIO output: TWINT &amp;&amp; TWIE.
    /// </summary>
    public class AVR_TWI : SimpleContainer<II2CPeripheral>, IBytePeripheral, IKnownSize
    {
        public AVR_TWI(IMachine machine, long frequency = 16000000) : base(machine)
        {
            clock = new AVR_CycleClock(machine, this, frequency, "scl");
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 6;

        public GPIO IRQ { get; }

        public override void Reset()
        {
            clock.Reset();
            twbr = 0;
            twsr = 0xF8;
            twar = 0xFE;
            twdr = 0xFF;
            twcr = 0;
            twamr = 0;
            state = State.Idle;
            device = null;
            writeBuffer.Clear();
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0: return twbr;
            case 1: return twsr;
            case 2: return twar;
            case 3: return twdr;
            case 4: return twcr;
            case 5: return twamr;
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0: twbr = value; break;
            case 1: twsr = (byte)((twsr & 0xF8) | (value & 0x03)); break;
            case 2: twar = value; break;
            case 3:
                if((twcr & 0x80) == 0 && clock.Pending)
                {
                    twcr |= 0x08;   // TWWC: write while busy
                }
                else
                {
                    twdr = value;
                }
                break;
            case 4: WriteControl(value); break;
            case 5: twamr = (byte)(value & 0xFE); break;
            default: break;
            }
            Update();
        }

        private enum State { Idle, Started, Transmit, Receive }

        private ulong BitCycles
        {
            get
            {
                var prescale = new ulong[] { 1, 4, 16, 64 }[twsr & 3];
                return Math.Max(1UL, 16UL + 2UL * twbr * prescale);
            }
        }

        private void WriteControl(byte value)
        {
            var clearInt = (value & 0x80) != 0;
            twcr = (byte)((twcr & 0x80) | (value & 0x7F));
            if(clearInt)
            {
                twcr &= 0x7F;
            }
            twcr &= 0xF7;   // TWWC cleared with TWINT
            if((twcr & 0x04) == 0)
            {
                // TWEN clear: the interface is off
                clock.Cancel();
                Flush(true);
                state = State.Idle;
                twcr &= 0x0F & ~0x08;
                return;
            }
            if(!clearInt)
            {
                return;
            }
            if((value & 0x20) != 0)
            {
                // (repeated) START
                var repeated = state != State.Idle;
                Flush(false);
                Complete(BitCycles, repeated ? (byte)0x10 : (byte)0x08, State.Started);
                return;
            }
            if((value & 0x10) != 0)
            {
                // STOP: TWINT is not set afterwards
                Flush(true);
                state = State.Idle;
                twsr = (byte)((twsr & 3) | 0xF8);
                twcr &= 0xEF;
                return;
            }
            switch(state)
            {
            case State.Started:
            {
                var address = twdr >> 1;
                var read = (twdr & 1) != 0;
                TryGetByAddress(address, out device);
                if(device == null)
                {
                    Complete(9 * BitCycles, read ? (byte)0x48 : (byte)0x20, State.Started);
                }
                else
                {
                    Complete(9 * BitCycles, read ? (byte)0x40 : (byte)0x18, read ? State.Receive : State.Transmit);
                }
                break;
            }
            case State.Transmit:
                writeBuffer.Add(twdr);
                Complete(9 * BitCycles, 0x28, State.Transmit);
                break;
            case State.Receive:
            {
                var ack = (twcr & 0x40) != 0;
                var data = device.Read(1);
                receivedByte = data.Length > 0 ? data[0] : (byte)0xFF;
                Complete(9 * BitCycles, ack ? (byte)0x50 : (byte)0x58, State.Receive);
                break;
            }
            default:
                break;
            }
        }

        private void Complete(ulong cycles, byte status, State next)
        {
            var isReceive = status == 0x50 || status == 0x58;
            clock.Schedule(cycles, () =>
            {
                state = next;
                if(isReceive)
                {
                    twdr = receivedByte;
                }
                twsr = (byte)((twsr & 3) | status);
                twcr = (byte)((twcr | 0x80) & ~0x20 & 0xFF);
                Update();
            });
        }

        // pass the bytes written so far to the device; at STOP also end the transaction
        private void Flush(bool stop)
        {
            if(device != null && writeBuffer.Count > 0)
            {
                device.Write(writeBuffer.ToArray());
            }
            writeBuffer.Clear();
            if(stop && device != null)
            {
                device.FinishTransmission();
            }
            if(stop)
            {
                device = null;
            }
        }

        private void Update()
        {
            IRQ.Set((twcr & 0x81) == 0x81);
        }

        private readonly AVR_CycleClock clock;
        private readonly List<byte> writeBuffer = new List<byte>();
        private II2CPeripheral device;
        private State state;
        private byte twbr, twsr, twar, twdr, twcr, twamr, receivedByte;
    }
}
