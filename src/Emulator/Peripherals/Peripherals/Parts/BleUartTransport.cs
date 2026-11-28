//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// HCI UART (H4) transport between a host on <c>uart</c> and a <see cref="BleController"/> (<c>hci</c>), as for the
    /// Murata 1DX (CYW4343W) on the Arduino GIGA R1 that mbed's Cypress HCI driver talks to: host packets go to the
    /// controller as they complete; the controller's events and ACL data come back at once and, for what happens without a
    /// host command (scan reports, an emulated central's traffic), every <c>pollMicroseconds</c>.
    /// </summary>
    public class BleUartTransport : IPeripheral
    {
        public BleUartTransport(IMachine machine, IUART uart, IHciController hci, int pollMicroseconds = 2000)
        {
            this.machine = machine;
            this.uart = uart;
            this.hci = hci;
            this.pollMicroseconds = pollMicroseconds;
            uart.CharReceived += b =>
            {
                foreach(var p in h4.Feed(new[] { b }))
                {
                    hci.WritePacket(p);
                }
                Flush();
                StartPolling();
            };
        }

        public void Reset()
        {
            polling = false;
        }

        private void StartPolling()
        {
            if(polling)
            {
                return;
            }
            polling = true;
            Poll();
        }

        private void Poll()
        {
            machine.ScheduleAction(TimeInterval.FromMicroseconds((ulong)pollMicroseconds), _ =>
            {
                Flush();
                Poll();
            });
        }

        private void Flush()
        {
            byte[] p;
            while((p = hci.ReadPacket()) != null)
            {
                foreach(var b in p)
                {
                    uart.WriteChar(b);
                }
            }
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly IHciController hci;
        private readonly int pollMicroseconds;
        private readonly H4Assembler h4 = new H4Assembler();
        private bool polling;
    }
}
