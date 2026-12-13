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

namespace Antmicro.Renode.Peripherals.PIC
{
    /// <summary>
    /// AUSART or EUSART in asynchronous mode. Frames take their time on the line; received bytes go through the two-byte
    /// FIFO, with OERR when a third arrives. Synchronous mode, the ninth bit and automatic baud rate detection are not modelled.
    /// </summary>
    public class PIC_USART : IUART, IPeripheral
    {
        public PIC_USART(IMachine machine, PIC_DataSpace dataspace, int number = 1)
        {
            sfr = dataspace;
            var n = number.ToString();
            PICField F(string register, string field) => sfr.Field(register + n + "STA." + field, register + "STA" + n + "." + field, number == 1 ? register + "STA." + field : "-");
            enabled = F("RC", "SPEN");
            receive = F("RC", "CREN");
            overrun = F("RC", "OERR");
            transmit = F("TX", "TXEN");
            idle = F("TX", "TRMT");
            fast = F("TX", "BRGH");
            wide = sfr.Field("BAUDCON" + n + ".BRG16", "BAUD" + n + "CON.BRG16", number == 1 ? "BAUDCON.BRG16" : "-");
            baudLow = sfr.Register("SP" + n + "BRGL", "SPBRG" + n, number == 1 ? "SPBRG" : "-", number == 1 ? "SPBRGL" : "-");
            baudHigh = sfr.Register("SP" + n + "BRGH", "SPBRGH" + n, number == 1 ? "SPBRGH" : "-");
            receiveIdle = sfr.Field("BAUDCON.RCIDL");
            txFlag = sfr.Field(number == 1 ? "TXIF" : "-", "TX" + n + "IF");
            rxFlag = sfr.Field(number == 1 ? "RCIF" : "-", "RC" + n + "IF");
            var txreg = sfr.Register("TXREG" + n, "TX" + n + "REG", number == 1 ? "TXREG" : "-");
            var rcreg = sfr.Register("RCREG" + n, "RC" + n + "REG", number == 1 ? "RCREG" : "-");
            txEnd = sfr.Clock.NewAlarm("uart" + n + "-tx", OnSent);
            rxEnd = sfr.Clock.NewAlarm("uart" + n + "-rx", OnReceived);
            txreg.Written = (o, v) =>
            {
                if(!transmit.IsSet || !enabled.IsSet)
                {
                    return;
                }
                held = v;
                Load();
            };
            rcreg.Reading = () =>
            {
                if(fifo.Count > 0)
                {
                    last = fifo.Dequeue();
                    sfr.Set(rxFlag, fifo.Count > 0);
                }
                return last;
            };
            transmit.Register.Written += (o, v) =>
            {
                if(transmit.IsSet && transmit.In(o) == 0)
                {
                    sfr.Set(txFlag, held == null);
                }
                else if(!transmit.IsSet)
                {
                    held = null;
                    shift = null;
                    idle.Value = 1;
                    txEnd.Cancel();
                    sfr.Set(txFlag, false);
                }
            };
            receive.Register.Written += (o, v) =>
            {
                if(!receive.IsSet || !enabled.IsSet)
                {
                    overrun.Value = 0;
                    rxEnd.Cancel();
                    if(!enabled.IsSet)
                    {
                        fifo.Clear();
                        sfr.Set(rxFlag, false);
                    }
                }
                StartReceive();
            };
            sfr.WasReset += () =>
            {
                txEnd.Cancel();
                rxEnd.Cancel();
                held = shift = null;
                fifo.Clear();
                waiting.Clear();
            };
        }

        [field: Transient]
        public event Action<byte> CharReceived;

        public uint BaudRate => (uint)Math.Round(sfr.Clock.Frequency / CyclesPerBit);

        public Bits StopBits => Bits.One;

        public Parity ParityBit => Parity.None;

        public void Reset()
        {
        }

        /// <summary>A byte arrives at RX.</summary>
        public void WriteChar(byte value)
        {
            waiting.Enqueue(value);
            StartReceive();
        }

        private ulong CyclesPerBit => (ulong)((((baudHigh != null && wide.IsSet ? baudHigh.Value << 8 : 0) | baudLow.Value) + 1)
                                              * (fast.IsSet && wide.IsSet ? 4 : fast.IsSet || wide.IsSet ? 16 : 64));

        private void Load()
        {
            if(shift == null && held != null)
            {
                shift = held;
                held = null;
                idle.Value = 0;
                txEnd.In(10 * CyclesPerBit);
            }
            sfr.Set(txFlag, held == null);
        }

        private void OnSent()
        {
            var b = shift.Value;
            shift = null;
            if(held != null)
            {
                Load();
            }
            else
            {
                idle.Value = 1;
            }
            CharReceived?.Invoke(b);
        }

        private void StartReceive()
        {
            if(waiting.Count > 0 && !rxEnd.Pending && receive.IsSet && enabled.IsSet)
            {
                receiveIdle.Value = 0;
                rxEnd.In(10 * CyclesPerBit);
            }
        }

        private void OnReceived()
        {
            receiveIdle.Value = 1;
            if(waiting.Count == 0)
            {
                return;
            }
            var b = waiting.Dequeue();
            if(fifo.Count >= 2)
            {
                if(!overrun.IsSet)
                {
                    this.Log(LogLevel.Warning, "Receive overrun: the program does not read the data in time, reception stops until CREN is cleared");
                }
                overrun.Value = 1;
            }
            else if(!overrun.IsSet)
            {
                fifo.Enqueue(b);
                sfr.Set(rxFlag, true);
            }
            StartReceive();
        }

        private readonly PIC_DataSpace sfr;
        private readonly PICField enabled, receive, overrun, transmit, idle, fast, wide, txFlag, rxFlag, receiveIdle;
        private readonly PICRegister baudLow, baudHigh;
        private readonly CycleClock.Alarm txEnd, rxEnd;
        private readonly Queue<byte> fifo = new Queue<byte>();
        private readonly Queue<byte> waiting = new Queue<byte>();
        private byte? held, shift;
        private byte last;
    }

    internal class SerialRegisters
    {
        public SerialRegisters(PIC_DataSpace sfr, int number)
        {
            var n = number.ToString();
            PICRegister R(string a, string b) => sfr.Register("SSP" + n + a, number == 1 ? "SSP" + b : "-", "SSPCON" + n == "SSP" + a + n ? a : "-");
            Buffer = R("BUF", "BUF");
            Address = R("ADD", "ADD");
            Status = R("STAT", "STAT");
            Control1 = sfr.Register("SSP" + n + "CON1", number == 1 ? "SSPCON1" : "-", number == 1 ? "SSPCON" : "-");
            Control2 = sfr.Register("SSP" + n + "CON2", number == 1 ? "SSPCON2" : "-");
            Flag = sfr.Field("SSP" + n + "IF", number == 1 ? "SSPIF" : "-");
        }

        public bool Enabled => (Control1.Value & 0x20) != 0;
        public int Mode => Control1.Value & 15;

        public readonly PICRegister Buffer, Address, Status, Control1, Control2;
        public readonly PICField Flag;
    }

    /// <summary>
    /// The MSSP module as SPI master. Slaves are registered at their chip-select pin: 8 * port (A = 0) + bit; a slave at -1
    /// is always selected. Slave mode is not modelled.
    /// </summary>
    public class PIC_SPI : AVR_SPIHost
    {
        public PIC_SPI(IMachine machine, PIC_DataSpace dataspace, PIC_Timer2 timer2 = null, int number = 1) : base(machine)
        {
            sfr = dataspace;
            this.timer2 = timer2;
            regs = new SerialRegisters(sfr, number);
            end = sfr.Clock.NewAlarm("spi" + number, () =>
            {
                var slave = Selected();
                regs.Buffer.Value = slave != null ? slave.Transmit(sent) : (byte)0xFF;
                regs.Status.Value |= 1;         // BF
                sfr.Raise(regs.Flag);
            });
            regs.Buffer.Written += (o, v) =>
            {
                if(!Active)
                {
                    return;
                }
                if(end.Pending)
                {
                    regs.Buffer.Value = o;
                    regs.Control1.Value |= 0x80;        // WCOL
                    return;
                }
                sent = v;
                regs.Buffer.Value = o;
                regs.Status.Value &= 0xFE;
                end.In(8 * BitCycles);
            };
            regs.Buffer.Reading += () =>
            {
                if(Active)
                {
                    regs.Status.Value &= 0xFE;
                }
                return regs.Buffer.Value;
            };
            sfr.WasReset += end.Cancel;
        }

        public override void Reset()
        {
        }

        private bool Active => regs.Enabled && (regs.Mode <= 3 || regs.Mode == 10);

        private ulong BitCycles
        {
            get
            {
                switch(regs.Mode)
                {
                case 0: return 4;
                case 1: return 16;
                case 2: return 64;
                case 3: return timer2 != null ? 2 * timer2.CyclesPerCount * timer2.Counter.Modulo : 64;
                default: return 4 * (regs.Address.Value + 1UL);
                }
            }
        }

        private readonly PIC_DataSpace sfr;
        private readonly PIC_Timer2 timer2;
        private readonly SerialRegisters regs;
        private readonly CycleClock.Alarm end;
        private byte sent;
    }

    /// <summary>The MSSP module as I2C master, with the timing of its baud rate generator. Slave modes are not modelled.</summary>
    public class PIC_I2C : SimpleContainer<II2CPeripheral>
    {
        public PIC_I2C(IMachine machine, PIC_DataSpace dataspace, int number = 1) : base(machine)
        {
            sfr = dataspace;
            regs = new SerialRegisters(sfr, number);
            end = sfr.Clock.NewAlarm("i2c" + number, () =>
            {
                var a = action;
                action = null;
                a?.Invoke();
            });
            regs.Control2.Written += (o, v) =>
            {
                if(!Active || action != null)
                {
                    return;
                }
                var started = v & ~o & 0x1F;
                if((started & 1) != 0)
                {
                    Run(2, () => Started(1));
                }
                else if((started & 2) != 0)
                {
                    Run(2, () => Started(2));
                }
                else if((started & 4) != 0)
                {
                    Run(2, () =>
                    {
                        Finish();
                        regs.Status.Value = (byte)((regs.Status.Value & ~0x08) | 0x10);
                        Done(4);
                    });
                }
                else if((started & 8) != 0)
                {
                    Run(16, () =>
                    {
                        regs.Buffer.Value = target != null && reading ? target.Read(1).DefaultIfEmpty((byte)0xFF).First() : (byte)0xFF;
                        regs.Status.Value |= 1;
                        Done(8);
                    });
                }
                else if((started & 0x10) != 0)
                {
                    Run(2, () => Done(0x10));
                }
            };
            regs.Buffer.Written += (o, v) =>
            {
                if(!Active)
                {
                    return;
                }
                if(action != null)
                {
                    regs.Control1.Value |= 0x80;
                    return;
                }
                regs.Status.Value |= 0x05;      // BF, R/W: transmission in progress
                Run(18, () =>
                {
                    var acknowledged = Send(v);
                    regs.Control2.Value = (byte)((regs.Control2.Value & ~0x40) | (acknowledged ? 0 : 0x40));
                    regs.Status.Value &= 0xFA;
                    sfr.Raise(regs.Flag);
                });
            };
            regs.Buffer.Reading += () =>
            {
                if(Active)
                {
                    regs.Status.Value &= 0xFE;
                }
                return regs.Buffer.Value;
            };
            sfr.WasReset += () =>
            {
                end.Cancel();
                action = null;
                target = null;
                data.Clear();
                addressNext = false;
            };
        }

        public override void Reset()
        {
        }

        private bool Active => regs.Enabled && regs.Mode == 8;

        // in halves of a clock period
        private void Run(ulong halves, Action then)
        {
            action = then;
            end.In(halves * 2 * ((regs.Address.Value & 0x7FUL) + 1));
        }

        private void Started(byte bit)
        {
            Finish();
            addressNext = true;
            regs.Status.Value = (byte)((regs.Status.Value & ~0x10) | 0x08);
            Done(bit);
        }

        private void Done(byte bit)
        {
            regs.Control2.Value &= (byte)~bit;
            sfr.Raise(regs.Flag);
        }

        private bool Send(byte v)
        {
            if(addressNext)
            {
                addressNext = false;
                reading = (v & 1) != 0;
                ChildCollection.TryGetValue(v >> 1, out target);
                return target != null;
            }
            if(target == null || reading)
            {
                return false;
            }
            data.Add(v);
            return true;
        }

        private void Finish()
        {
            if(target != null)
            {
                if(data.Count > 0)
                {
                    target.Write(data.ToArray());
                    data.Clear();
                }
                target.FinishTransmission();
            }
            target = null;
        }

        private readonly PIC_DataSpace sfr;
        private readonly SerialRegisters regs;
        private readonly CycleClock.Alarm end;
        private readonly List<byte> data = new List<byte>();
        private Action action;
        private II2CPeripheral target;
        private bool addressNext, reading;
    }
}
