//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.MCS51
{
    /// <summary>
    /// The serial port in its modes 1, 2 and 3 (the ninth bit is sent but not shown), with the baud rate of timer 1 or 2.
    /// In mode 0 a byte goes out as it is written, without clock and data on the pins.
    /// </summary>
    public class MCS51_UART : IUART
    {
        public MCS51_UART(IMachine machine, MCS51_System system)
        {
            this.system = system;
            txEnd = system.Clock.NewAlarm("uart-tx", () =>
            {
                system.Raise(SCON, 2);
                CharReceived?.Invoke(sending);
            });
            rxEnd = system.Clock.NewAlarm("uart-rx", OnReceived);
            system.SerialBuffer = () => buffer;
            system.SerialWritten += (a, v) =>
            {
                if(a == SCON)
                {
                    StartReceive();
                }
                else
                {
                    sending = v;
                    txEnd.In(Frame(true));
                }
            };
            system.WasReset += () =>
            {
                txEnd.Cancel();
                rxEnd.Cancel();
                waiting.Clear();
            };
        }

        [field: Transient]
        public event Action<byte> CharReceived;

        public uint BaudRate => (uint)Math.Round(system.Clock.Frequency / Bit(true));

        public Bits StopBits => Bits.One;

        public Parity ParityBit => Parity.None;

        public void Reset()
        {
        }

        public void WriteChar(byte value)
        {
            waiting.Enqueue(value);
            StartReceive();
        }

        private int Mode => system[SCON] >> 6;

        private double Bit(bool transmit)
        {
            switch(Mode)
            {
            case 0: return 12;
            case 2: return (system[0x87] & 0x80) != 0 ? 32 : 64;
            default: return system.SerialBit(transmit);
            }
        }

        private ulong Frame(bool transmit) => (ulong)((Mode == 0 ? 8 : Mode == 1 ? 10 : 11) * Bit(transmit));

        private void StartReceive()
        {
            if(waiting.Count > 0 && !rxEnd.Pending && (system[SCON] & 0x10) != 0)
            {
                rxEnd.In(Frame(false));
            }
        }

        private void OnReceived()
        {
            if(waiting.Count == 0)
            {
                return;
            }
            var b = waiting.Dequeue();
            // lost when the last byte was not taken (RI still set)
            if((system[SCON] & 1) == 0)
            {
                buffer = b;
                if(Mode == 1)
                {
                    system[SCON] |= 4;              // RB8: the stop bit
                }
                system.Raise(SCON, 1);
            }
            else
            {
                this.Log(LogLevel.Warning, "Byte 0x{0:X2} lost: RI is still set from the one before", b);
            }
            StartReceive();
        }

        private const int SCON = 0x98;

        private readonly MCS51_System system;
        private readonly CycleClock.Alarm txEnd, rxEnd;
        private readonly Queue<byte> waiting = new Queue<byte>();
        private byte sending, buffer;
    }
}
