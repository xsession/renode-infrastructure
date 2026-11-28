//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
#nullable enable
using System;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.USB;
using Antmicro.Renode.Extensions.Utilities.USB;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.USB
{
    /// <summary>
    /// A USB host that turns a device's serial interface (USB CDC ACM, or any bulk IN/OUT pair) into a UART: what
    /// the device sends on its first bulk IN endpoint outside a mass-storage interface comes out as received
    /// characters, and characters written to this UART go to the first bulk OUT endpoint. So a socket terminal,
    /// an analyzer or `uart:` checks see the firmware's USB serial port like any UART
    /// (<c>connector Connect sysbus.usbSerial term</c>). <c>Attach device</c> connects the device; Renode's
    /// <see cref="USBHost"/> enumerates it once it connects (retried every <c>retryMilliseconds</c>, up to
    /// <c>retries</c> times), and the host raises DTR and RTS on a CDC control interface (SET_CONTROL_LINE_STATE).
    /// </summary>
    public class USBSerialHost : USBHost, IUART
    {
        public USBSerialHost(IMachine machine, uint retryMilliseconds = 20, uint retries = 100000)
            : base(retryMilliseconds, retries)
        {
            this.machine = machine;
        }

        public void Attach(IUSBDevice device)
        {
            Register(device, new NumberRegistrationPoint<int>(0));
        }

        public void WriteChar(byte value)
        {
            if(outPipe == null)
            {
                this.Log(LogLevel.Warning, "no bulk OUT endpoint yet: 0x{0:X2} dropped", value);
                return;
            }
            outPipe.Write(new[] { value });
        }

        public bool Configured { get; private set; }

        public uint BaudRate => 115200;

        public Bits StopBits => Bits.One;

        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte>? CharReceived;

        protected override void DeviceEnumerated(IUSBConnection conn)
        {
            var ep0 = conn.ConnectEndpointSetup(0);
            if(ep0 == null)
            {
                return;
            }
            ep0.ReadConfigurationDescriptor(0, res =>
            {
                var (_, descriptors) = res;
                foreach(var (iface, items) in IDescriptor.EnumerateInterfaceDescriptors(descriptors))
                {
                    if(iface.Class == 0x08)
                    {
                        continue; // mass storage
                    }
                    foreach(var endpoint in items.OfType<EndpointDescriptor>())
                    {
                        if((endpoint.Attributes & 3) != 2)
                        {
                            continue;
                        }
                        if(endpoint.Direction == EndpointDirection.In && inPipe == null)
                        {
                            inPipe = conn.ConnectEndpointRead(endpoint.EndpointNumber);
                            if(inPipe != null)
                            {
                                var pipe = inPipe;
                                pipe.NewPacket += () => machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => Drain(pipe));
                                Drain(pipe);
                            }
                        }
                        else if(endpoint.Direction == EndpointDirection.Out && outPipe == null)
                        {
                            outPipe = conn.ConnectEndpointWrite(endpoint.EndpointNumber);
                        }
                    }
                    if(iface.Class == (byte)USBClassCode.CommunicationsCDCControl)
                    {
                        ep0.CDCControlLineState(iface.Number, rts: true, dtr: true, () => this.Log(LogLevel.Debug, "CDC DTR set"));
                    }
                }
                Configured = true;
                this.Log(LogLevel.Info, "USB serial device configured (IN {0}, OUT {1})", inPipe != null, outPipe != null);
            });
        }

        private void Drain(IUSBPipeRead pipe)
        {
            while(pipe.TryRead(out var data))
            {
                foreach(var b in data)
                {
                    CharReceived?.Invoke(b);
                }
            }
        }

        private readonly IMachine machine;
        private IUSBPipeRead? inPipe;
        private IUSBPipeWrite? outPipe;
    }
}
