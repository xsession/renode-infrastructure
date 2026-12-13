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
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// PMBus module (PMBUSA of the F28004x, 0x6400) as a bus controller: quick, byte, word, block, process call and group messages with one or two
    /// command bytes and the packet error code, to any I2C device model of the platform. The target (slave) mode, the bus time-outs and
    /// the GPIO use of the four pins are not modelled. Inputs: 0 ALERT (low active), 1 CONTROL.
    /// </summary>
    public class C2000_PMBus : SimpleContainer<II2CPeripheral>, IWordPeripheral, IDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public C2000_PMBus(IMachine machine) : base(machine)
        {
            INT = new GPIO();
            next = new LimitTimer(machine.ClockSource, 100000, this, "bytes", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            next.LimitReached += OnBytes;
            Reset();
        }

        public long Size => 0x40;
        public GPIO INT { get; }
        public IC2000_System System { get; set; }
        public int ClockRegister { get; set; } = -1;
        public int ClockBit { get; set; } = -1;

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[5] = 0x3FF;
            status = BusFree;
            alert = true;
            controlPin = true;
            stage = Stage.Idle;
            next.Enabled = false;
            received.Clear();
            INT.Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && alert != value)
            {
                alert = value;
                if(!value)
                {
                    Flag(AlertEdge);
                }
            }
            else if(number == 1 && controlPin != value)
            {
                controlPin = value;
                if(value == ((regs[8] & 0x20) != 0))
                {
                    Flag(ControlEdge);
                }
            }
        }

        public ushort ReadWord(long offset)
        {
            var low = (offset & 2) == 0;
            if(low)
            {
                held = ReadDoubleWord(offset);
            }
            return low ? (ushort)held : (ushort)(held >> 16);
        }

        public uint ReadDoubleWord(long offset)
        {
            if(!Clocked)
            {
                return 0;
            }
            switch(offset >> 2)
            {
            case 2:
                var r = receive;
                return r;
            case 4:
                var s = status | (alert ? 1u << 18 : 0) | (controlPin ? 1u << 19 : 0) | 3u << 20
                    | (stage != Stage.Idle ? 1u << 12 | 1u << 15 : 0);
                status &= BusFree;              // the events clear when read
                return s;
            default:
                return offset >> 2 < regs.Length ? regs[offset >> 2] : 0;
            }
        }

        public void WriteWord(long offset, ushort value)
        {
            // the registers act when their high word is written
            var i = offset >> 2;
            if(i >= regs.Length)
            {
                return;
            }
            if((offset & 2) == 0)
            {
                latch = value;
                latched = i;
                if(i != 0)
                {
                    WriteDoubleWord(offset, (regs[i] & 0xFFFF0000) | value);
                }
            }
            else
            {
                WriteDoubleWord(offset & ~3L, (uint)value << 16 | (latched == i ? latch : regs[i] & 0xFFFF));
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(!Clocked)
            {
                return;
            }
            C2000_Peripheral.SyncTime(machine);
            var i = offset >> 2;
            switch(i)
            {
            case 0:
                regs[0] = value;
                StartMessage();
                break;
            case 1:
                regs[1] = value;
                if(stage == Stage.Request)
                {
                    stage = Stage.Write;
                    Plan(Math.Min(4, left));
                }
                break;
            case 3:
                regs[3] = value & 1;
                if(stage == Stage.Hold)
                {
                    if((value & 1) != 0)
                    {
                        stage = Stage.Read;
                        Plan(Math.Min(4, left));
                    }
                    else
                    {
                        Finish(false);
                    }
                }
                break;
            case 2: case 4: case 7:
                break;
            case 8:
                regs[8] = value & ~1u;
                if((value & 1) != 0)
                {
                    stage = Stage.Idle;
                    next.Enabled = false;
                    status = BusFree;
                }
                break;
            default:
                if(i < regs.Length)
                {
                    regs[i] = value;
                    UpdateInterrupt();
                }
                break;
            }
        }

        private bool Clocked => System == null || ClockRegister < 0 || System.ClockEnabled(ClockRegister, ClockBit);
        private bool PecOn => (regs[0] >> 18 & 1) != 0;
        private bool IsRead => (regs[0] & 1) != 0;
        private bool ProcessCall => (regs[0] >> 20 & 1) != 0;

        private void StartMessage()
        {
            if((regs[8] >> 22 & 1) == 0 || stage != Stage.Idle)
            {
                return;
            }
            var address = (int)(regs[0] >> 1) & 0x7F;
            sent.Clear();
            received.Clear();
            receivedCount = 0;
            status &= ~BusFree;
            pec = Crc(0, (byte)(address << 1 | (IsRead && Commands == 0 ? 1 : 0)));
            if(!TryGetByAddress(address, out target))
            {
                target = null;
                stage = Stage.NoAnswer;
                Plan(1);
                return;
            }
            if(IsRead)
            {
                for(var k = 0; k < Commands; k++)
                {
                    Send((byte)(regs[1] >> (8 * k)));
                }
                if(Commands > 0)
                {
                    target.Write(sent.ToArray());
                    sent.Clear();
                    pec = Crc(pec, (byte)(address << 1 | 1));
                }
                left = Count;
                stage = Stage.Read;
                Plan(Commands + Math.Min(4, left) + 2);
                return;
            }
            left = Count + Commands;
            stage = Stage.Write;
            Plan(Math.Min(4, left) + 1);
        }

        private int Commands => (regs[0] >> 17 & 1) != 0 ? 2 : (int)(regs[0] >> 16 & 1);
        private int Count => (int)(regs[0] >> 8) & 0xFF;

        private void OnBytes()
        {
            next.Enabled = false;
            switch(stage)
            {
            case Stage.NoAnswer:
                stage = Stage.Idle;
                Flag(Nack | EndOfMessage | BusFree);
                break;
            case Stage.Write:
                var n = Math.Min(4, left);
                for(var k = 0; k < n; k++)
                {
                    Send((byte)(regs[1] >> (8 * k)));
                }
                left -= n;
                if(left > 0)
                {
                    stage = Stage.Request;
                    Flag(DataRequest);
                    break;
                }
                if(ProcessCall)
                {
                    target.Write(sent.ToArray());
                    sent.Clear();
                    pec = Crc(pec, (byte)((regs[0] & 0xFE) | 1));
                    left = 2;
                    stage = Stage.Read;
                    Plan(3);
                    break;
                }
                if(PecOn)
                {
                    sent.Add(pec);
                }
                if(sent.Count > 0)
                {
                    target.Write(sent.ToArray());
                }
                Finish(false);
                break;
            case Stage.Read:
                if(receivedCount == 0 && received.Count == 0 && left > 0)
                {
                    var data = target.Read(left + (PecOn ? 1 : 0)) ?? new byte[0];
                    for(var k = 0; k < left + (PecOn ? 1 : 0); k++)
                    {
                        received.Enqueue(k < data.Length ? data[k] : (byte)0xFF);
                    }
                }
                var count = Math.Min(4, left);
                receive = 0;
                for(var k = 0; k < count; k++)
                {
                    var b = received.Dequeue();
                    pec = Crc(pec, b);
                    receive |= (uint)b << (8 * k);
                }
                receivedCount += count;
                left -= count;
                var valid = false;
                if(left == 0 && PecOn && received.Count > 0)
                {
                    valid = received.Dequeue() == pec;
                }
                status = (status & ~7u) | (uint)count;
                if(left > 0)
                {
                    stage = Stage.Hold;
                    Flag(DataReady);
                }
                else
                {
                    status |= DataReady;
                    Finish(valid);
                }
                break;
            }
        }

        private void Finish(bool valid)
        {
            stage = Stage.Idle;
            next.Enabled = false;
            if((regs[0] >> 19 & 1) == 0)
            {
                target?.FinishTransmission();       // a group command goes on with the next target, without a stop
            }
            Flag(EndOfMessage | BusFree | (valid ? PecValid : 0));
        }

        private void Send(byte b)
        {
            sent.Add(b);
            pec = Crc(pec, b);
        }

        private void Plan(int bytes)
        {
            // bus clock from the timing registers (module clock = SYSCLK / divider), else 100 or 400 kHz
            var module = (System?.SysClk ?? 100000000) / ((regs[8] >> 23 & 0x1F) + 1);
            var rate = (regs[9] & 1) != 0 && (regs[10] >> 16 & 0xFF) != 0 ? module / ((regs[10] >> 16 & 0xFF) + 4) : (regs[8] & 8) != 0 ? 400000u : 100000u;
            next.Frequency = Math.Max(1, rate);
            next.Limit = (ulong)Math.Max(1, 9 * bytes);
            next.Value = 0;
            next.Enabled = true;
        }

        private void Flag(uint flags)
        {
            status |= flags;
            events |= flags;
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            for(var k = 0; k < masked.Length; k++)
            {
                if((events & masked[k]) != 0 && (regs[5] >> k & 1) == 0)
                {
                    INT.Blink();
                    break;
                }
            }
            events = 0;
        }

        private static byte Crc(byte crc, byte value)
        {
            var c = (uint)(crc ^ value);
            for(var k = 0; k < 8; k++)
            {
                c = (c & 0x80) != 0 ? (c << 1) ^ 0x107 : c << 1;
            }
            return (byte)c;
        }

        private const uint DataReady = 1u << 3, DataRequest = 1u << 4, EndOfMessage = 1u << 5, Nack = 1u << 6, PecValid = 1u << 7,
            BusFree = 1u << 13, AlertEdge = 1u << 16, ControlEdge = 1u << 17;
        private static readonly uint[] masked = { BusFree, 1u << 8, DataReady, DataRequest, 1u << 10, EndOfMessage, AlertEdge, ControlEdge, 1u << 14, 1u << 9 };

        private enum Stage
        {
            Idle,
            NoAnswer,
            Write,
            Request,
            Read,
            Hold
        }

        private Stage stage;
        private uint status, receive, held, events, latch;
        private long latched = -1;
        private int left, receivedCount;
        private byte pec;
        private bool alert, controlPin;
        private II2CPeripheral target;
        private readonly uint[] regs = new uint[16];
        private readonly List<byte> sent = new List<byte>();
        private readonly Queue<byte> received = new Queue<byte>();
        private readonly LimitTimer next;
    }
}
