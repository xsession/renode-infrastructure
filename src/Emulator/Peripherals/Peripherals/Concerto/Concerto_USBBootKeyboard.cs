//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core.USB;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.USB;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// A full-speed USB HID boot-protocol keyboard for host-mode firmware (TI's usb_host_keyboard): one
    /// interrupt IN endpoint with 8-byte packets carrying the 8-byte boot report (modifiers, reserved, six
    /// key usages), polled every 10 ms. (Renode's USBKeyboard sends the report as two 4-byte packets, which
    /// boot-protocol hosts read as two reports.) <c>TypeText "text"</c> presses and releases a key per
    /// character (US layout, Shift for capitals and symbols).
    /// </summary>
    public class Concerto_USBBootKeyboard : IUSBDevice
    {
        public Concerto_USBBootKeyboard()
        {
            usbCore = new USBDeviceCore(this)
                .WithConfiguration(configure: c =>
                    c.WithInterface(new Core.USB.HID.Interface(this, 0,
                        subClassCode: (byte)Core.USB.HID.SubclassCode.BootInterfaceSubclass,
                        protocol: (byte)Core.USB.HID.Protocol.Keyboard,
                        reportDescriptor: new Core.USB.HID.ReportDescriptor(ReportDescriptor)),
                        configure: i =>
                            i.WithEndpoint(
                                Direction.DeviceToHost,
                                EndpointTransferType.Interrupt,
                                maximumPacketSize: 8,
                                interval: 10,
                                createdEndpoint: out endpoint)));
        }

        public void Reset()
        {
            usbCore.Reset();
        }

        public IUSBConnection ConnectUSB() => usbCore;

        public byte Address => usbCore.Address;

        /// <summary>Send one report: <paramref name="modifiers"/> and one key usage (0: none).</summary>
        public void Report(byte modifiers, byte usage)
        {
            using(var p = endpoint.DevicePreparePacket())
            {
                p.Add(modifiers);
                p.Add(0);
                p.Add(usage);
                for(var i = 0; i < 5; i++)
                {
                    p.Add(0);
                }
            }
        }

        public void TypeText(string text)
        {
            foreach(var c in text)
            {
                if(!Usage(c, out var usage, out var shift))
                {
                    this.Log(LogLevel.Warning, "no key for '{0}'", c);
                    continue;
                }
                Report(shift ? (byte)0x02 : (byte)0, usage);
                Report(0, 0);
            }
        }

        private static bool Usage(char c, out byte usage, out bool shift)
        {
            shift = false;
            usage = 0;
            if(c >= 'a' && c <= 'z')
            {
                usage = (byte)(0x04 + c - 'a');
            }
            else if(c >= 'A' && c <= 'Z')
            {
                usage = (byte)(0x04 + c - 'A');
                shift = true;
            }
            else if(c >= '1' && c <= '9')
            {
                usage = (byte)(0x1E + c - '1');
            }
            else if(c == '0')
            {
                usage = 0x27;
            }
            else
            {
                const string plain = "\n\0\b\t -=[]\\\0;'`,./";
                const string shifted = "\0\0\0\0\0_+{}|\0:\"~<>?";
                var i = plain.IndexOf(c);
                if(c != '\0' && i >= 0)
                {
                    usage = (byte)(0x28 + i);
                }
                else if(c != '\0' && (i = shifted.IndexOf(c)) >= 0)
                {
                    usage = (byte)(0x28 + i);
                    shift = true;
                }
                else
                {
                    i = "!@#$%^&*()".IndexOf(c);
                    if(i < 0)
                    {
                        return false;
                    }
                    usage = (byte)(0x1E + i);
                    shift = true;
                }
            }
            return true;
        }

        private USBEndpoint endpoint;
        private readonly USBDeviceCore usbCore;

        // the HID 1.11 appendix B.1 boot keyboard report
        private static readonly byte[] ReportDescriptor =
        {
            0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01,
            0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01, 0x75, 0x08, 0x81, 0x01, 0x95, 0x05, 0x75, 0x01,
            0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01, 0x95, 0x06,
            0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00, 0xC0
        };
    }
}
