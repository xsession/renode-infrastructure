//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.AVR;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.STM8
{
    /// <summary>The UART in asynchronous mode, with the time its frames take. LIN, smartcard, IrDA and synchronous modes are not modelled.</summary>
    public class STM8_UART : IUART, IBytePeripheral, IKnownSize
    {
        public STM8_UART(IMachine machine, STM8_System system, int transmit = 17, int receive = 18)
        {
            this.system = system;
            this.transmit = transmit;
            this.receive = receive;
            txEnd = system.Master.NewAlarm("uart-tx", () =>
            {
                CharReceived?.Invoke(shift);
                if(full)
                {
                    Send();
                }
                else
                {
                    status |= 0x40;             // TC
                }
                UpdateInterrupts();
            });
            rxEnd = system.Master.NewAlarm("uart-rx", OnReceived);
            idle = system.Master.NewAlarm("uart-idle", () =>
            {
                status |= 0x10;
                UpdateInterrupts();
            });
            system.WasReset += OnReset;
            OnReset();
        }

        [field: Transient]
        public event Action<byte> CharReceived;

        public long Size => 11;

        public uint BaudRate => Divider == 0 ? 0 : (uint)Math.Round(system.Master.Frequency / Divider);

        public Bits StopBits => (registers[6] >> 4 & 3) == 2 ? Bits.Two : Bits.One;

        public Parity ParityBit => (registers[4] & 4) == 0 ? Parity.None : (registers[4] & 2) != 0 ? Parity.Odd : Parity.Even;

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0:
                statusRead = status;
                return status;
            case 1:
                // reading SR, then DR clears the flags seen
                status &= (byte)~(0x20 | (statusRead & 0x1F));
                statusRead = 0;
                UpdateInterrupts();
                StartReceive();
                return data;
            default: return registers[offset];
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0:
                status &= (byte)(value | 0x9F);             // TC and RXNE by writing 0
                UpdateInterrupts();
                break;
            case 1:
                if((registers[5] & 8) == 0 || (registers[4] & 0x20) != 0)
                {
                    break;
                }
                hold = value;
                full = true;
                status &= 0x7F;
                if((statusRead & 0x40) != 0)
                {
                    status &= 0xBF;
                }
                if(!txEnd.Pending)
                {
                    Send();
                }
                UpdateInterrupts();
                break;
            case 5:
                registers[offset] = value;
                StartReceive();
                UpdateInterrupts();
                break;
            default:
                registers[offset] = value;
                UpdateInterrupts();
                break;
            }
        }

        public void WriteChar(byte value)
        {
            waiting.Enqueue(value);
            StartReceive();
        }

        public void Reset()
        {
        }

        private uint Divider => (uint)((registers[3] & 0xF0) << 8 | registers[2] << 4 | (registers[3] & 15));

        private ulong Frame => Math.Max(16, Divider) * (10UL + ((registers[4] & 0x10) != 0 ? 1UL : 0) + (StopBits == Bits.Two ? 1UL : 0));

        private void Send()
        {
            shift = hold;
            full = false;
            status = (byte)((status | 0x80) & 0xBF);
            txEnd.In(Frame);
        }

        private void StartReceive()
        {
            if(waiting.Count > 0 && !rxEnd.Pending && (registers[5] & 4) != 0 && (registers[4] & 0x20) == 0)
            {
                idle.Cancel();
                rxEnd.In(Frame);
            }
        }

        private void OnReceived()
        {
            if(waiting.Count == 0)
            {
                return;
            }
            var b = waiting.Dequeue();
            if((status & 0x20) != 0)
            {
                status |= 8;                    // OR: this byte is lost
                this.Log(LogLevel.Warning, "Byte 0x{0:X2} lost: the one before was not read", b);
            }
            else
            {
                data = b;
                status |= 0x20;
            }
            UpdateInterrupts();
            idle.In(Frame);
            StartReceive();
        }

        private void UpdateInterrupts()
        {
            var c = registers[5];
            system.SetLine(transmit, (status & c & 0xC0) != 0);
            system.SetLine(receive, ((status & 0x28) != 0 && (c & 0x20) != 0) || (status & c & 0x10) != 0);
        }

        private void OnReset()
        {
            Array.Clear(registers, 0, registers.Length);
            status = 0xC0;
            statusRead = 0;
            full = false;
            waiting.Clear();
            txEnd.Cancel();
            rxEnd.Cancel();
            idle.Cancel();
        }

        private readonly STM8_System system;
        private readonly int transmit, receive;
        private readonly CycleClock.Alarm txEnd, rxEnd, idle;
        private readonly Queue<byte> waiting = new Queue<byte>();
        private readonly byte[] registers = new byte[11];
        private byte status, statusRead, hold, shift, data;
        private bool full;
    }

    /// <summary>
    /// SPI as master. Devices are registered with their chip select pin: 8 * port + bit, "flash: SPI.... @ spi 3" for PA3. Slave mode and
    /// CRC are not modelled.
    /// </summary>
    public class STM8_SPI : AVR_SPIHost, IBytePeripheral, IKnownSize
    {
        public STM8_SPI(IMachine machine, STM8_System system, int interrupt = 10) : base(machine)
        {
            this.system = system;
            this.interrupt = interrupt;
            end = system.Master.NewAlarm("spi", OnEnd);
            system.WasReset += OnReset;
            OnReset();
        }

        public long Size => 8;

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 3: return (byte)(status | (end.Pending ? 0x80 : 0));
            case 4:
                status &= 0xFE;
                Update();
                return received;
            default: return registers[offset];
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 3: status &= (byte)(value | 0xEF); break;
            case 4:
                if((registers[0] & 0x44) != 0x44)
                {
                    break;
                }
                hold = value;
                full = true;
                status &= 0xFD;
                if(!end.Pending)
                {
                    Start();
                }
                Update();
                break;
            default:
                registers[offset] = value;
                Update();
                break;
            }
        }

        public override void Reset()
        {
        }

        private void Start()
        {
            shift = hold;
            full = false;
            status |= 2;
            end.In(8UL * (2UL << (registers[0] >> 3 & 7)));
        }

        private void OnEnd()
        {
            var slave = Selected();
            var low = (registers[0] & 0x80) != 0;
            var v = slave != null ? slave.Transmit(low ? Reverse(shift) : shift) : (byte)0xFF;
            if((status & 1) != 0)
            {
                status |= 0x40;                 // OVR
            }
            else
            {
                received = low ? Reverse(v) : v;
                status |= 1;
            }
            if(full)
            {
                Start();
            }
            Update();
        }

        private static byte Reverse(byte v)
        {
            var r = 0;
            for(var i = 0; i < 8; i++)
            {
                r |= (v >> i & 1) << (7 - i);
            }
            return (byte)r;
        }

        private void Update()
        {
            var c = registers[2];
            system.SetLine(interrupt, (registers[0] & 0x40) != 0
                           && (((c & 0x80) != 0 && (status & 2) != 0) || ((c & 0x40) != 0 && (status & 1) != 0) || ((c & 0x20) != 0 && (status & 0x70) != 0)));
        }

        private void OnReset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[5] = 7;
            status = 2;
            full = false;
            end.Cancel();
        }

        private readonly STM8_System system;
        private readonly int interrupt;
        private readonly CycleClock.Alarm end;
        private readonly byte[] registers = new byte[8];
        private byte status, hold, shift, received;
        private bool full;
    }

    /// <summary>I2C as master, with its event flags and the time of its bytes. Slave mode is not modelled.</summary>
    public class STM8_I2C : SimpleContainer<II2CPeripheral>, IBytePeripheral, IKnownSize
    {
        public STM8_I2C(IMachine machine, STM8_System system, int interrupt = 19) : base(machine)
        {
            this.system = system;
            this.interrupt = interrupt;
            end = system.Master.NewAlarm("i2c", () =>
            {
                var a = action;
                action = null;
                a?.Invoke();
                Continue();
                Update();
            });
            system.WasReset += OnReset;
            OnReset();
        }

        public long Size => 15;

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 1: return control;
            case 6:
            {
                var v = data;
                status1 &= 0xFB;                // BTF
                if(shiftFull)
                {
                    data = shift;               // the byte that waited
                    shiftFull = false;
                }
                else
                {
                    status1 &= 0xBF;
                }
                Continue();
                Update();
                return v;
            }
            case 7:
                status1Read = true;
                return status1;
            case 9:
            {
                var v = status3;
                if(status1Read && (status1 & 2) != 0)
                {
                    status1 &= 0xFD;            // ADDR: the data phase begins
                    if(transmitting)
                    {
                        status1 |= 0x80;
                    }
                    Continue();
                    Update();
                }
                return v;
            }
            case 8: return status2;
            default: return registers[offset];
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0:
                registers[0] = value;
                if((value & 1) == 0)
                {
                    Finish();
                    Clear();
                }
                break;
            case 1:
                if((value & 0x80) != 0)
                {
                    Finish();
                    Clear();
                    control = value;
                    break;
                }
                control = value;
                Continue();
                break;
            case 6:
                if((status1 & 1) != 0)
                {
                    status1 &= 0xFE;            // SB: this is the address
                    Run(9, () => SendAddress(value));
                    break;
                }
                if(transmitting && (status3 & 1) != 0)
                {
                    status1 &= 0xFB;
                    if(action == null)
                    {
                        Transmit(value);
                    }
                    else
                    {
                        data = value;
                        waiting = true;
                        status1 &= 0x7F;
                    }
                }
                break;
            case 7: break;
            case 8: status2 &= value; break;
            default: registers[offset] = value; break;
            }
            Update();
        }

        public override void Reset()
        {
        }

        private bool Enabled => (registers[0] & 1) != 0;

        // clock periods on the bus
        private void Run(uint bits, Action then)
        {
            var ccr = (ulong)((registers[12] & 15) << 8 | registers[11]);
            var period = (registers[12] & 0x80) == 0 ? 2 * ccr : (registers[12] & 0x40) == 0 ? 3 * ccr : 25 * ccr;
            action = then;
            end.In(bits * Math.Max(4, period));
        }

        // what the bus does next, if it is free
        private void Continue()
        {
            if(!Enabled || action != null)
            {
                return;
            }
            var stretched = (status1 & 0x03) != 0;
            if((control & 2) != 0 && !stretched && !waiting && (!receiving || stopAllowed || shiftFull))
            {
                Run(1, () =>
                {
                    Finish();
                    control &= 0xFD;
                    status1 &= 0x7B;
                    status3 = 0;
                    if((control & 1) != 0)
                    {
                        Continue();
                    }
                });
                return;
            }
            if((control & 1) != 0 && !stretched && !waiting && (!receiving || stopAllowed || shiftFull))
            {
                Run(1, () =>
                {
                    Finish();
                    control &= 0xFE;
                    status1 = (byte)((status1 & 0x7B) | 1);
                    status3 = 3;                // master, busy
                });
                return;
            }
            if(waiting && !stretched)
            {
                waiting = false;
                Transmit(data);
                return;
            }
            if(receiving && !stretched && !shiftFull && !stopAllowed)
            {
                Run(9, Receive);
            }
        }

        private void Transmit(byte value)
        {
            status1 |= 0x80;                    // TXE: the byte is in the shift register
            Run(9, () =>
            {
                if(target != null)
                {
                    sent.Add(value);
                }
                if(!waiting)
                {
                    status1 |= 4;
                }
            });
        }

        private void SendAddress(byte address)
        {
            ChildCollection.TryGetValue(address >> 1, out target);
            if(target == null)
            {
                status2 |= 4;                   // AF
                return;
            }
            transmitting = (address & 1) == 0;
            receiving = !transmitting;
            stopAllowed = false;
            acknowledgeNext = true;
            status1 |= 2;
            status3 = (byte)(transmitting ? 7 : 3);
        }

        private void Receive()
        {
            var b = target?.Read(1).DefaultIfEmpty((byte)0xFF).First() ?? 0xFF;
            // with POS the acknowledge bit is for the byte after this one
            var acknowledged = (control & 8) != 0 ? acknowledgeNext : (control & 4) != 0;
            acknowledgeNext = (control & 4) != 0;
            if(!acknowledged)
            {
                stopAllowed = true;             // the slave lets go: no more bytes
            }
            if((status1 & 0x40) != 0)
            {
                shift = b;
                shiftFull = true;
                status1 |= 4;
            }
            else
            {
                data = b;
                status1 |= 0x40;
            }
        }

        private void Finish()
        {
            if(target != null)
            {
                if(sent.Count > 0)
                {
                    target.Write(sent.ToArray());
                    sent.Clear();
                }
                target.FinishTransmission();
            }
            target = null;
            transmitting = receiving = stopAllowed = false;
        }

        private void Update()
        {
            var i = registers[10];
            system.SetLine(interrupt, ((i & 2) != 0 && (status1 & 0x1F) != 0) || ((i & 6) == 6 && (status1 & 0xC0) != 0) || ((i & 1) != 0 && (status2 & 0x0F) != 0));
        }

        private void Clear()
        {
            status1 = status2 = status3 = control = 0;
            status1Read = waiting = shiftFull = false;
            action = null;
            end.Cancel();
        }

        private void OnReset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[13] = 2;
            target = null;
            sent.Clear();
            transmitting = receiving = stopAllowed = false;
            Clear();
        }

        private readonly STM8_System system;
        private readonly int interrupt;
        private readonly CycleClock.Alarm end;
        private readonly List<byte> sent = new List<byte>();
        private readonly byte[] registers = new byte[15];
        private II2CPeripheral target;
        private Action action;
        private byte control, status1, status2, status3, data, shift;
        private bool status1Read, transmitting, receiving, waiting, shiftFull, stopAllowed, acknowledgeNext;
    }
}
