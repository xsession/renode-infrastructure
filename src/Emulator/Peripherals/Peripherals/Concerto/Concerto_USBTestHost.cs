//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
#nullable enable
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.USB;
using Antmicro.Renode.Extensions.Utilities.USB;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.USB;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// A scriptable USB host for device-mode firmware (TI's usb_dev_* examples on <see cref="Concerto_USB"/>):
    /// <c>Attach</c> connects a device, which Renode's <see cref="USBHost"/> enumerates (SET_ADDRESS,
    /// SET_CONFIGURATION 1) once the device has connected (retried every <c>retryMilliseconds</c>). Then the
    /// host logs the device and configuration descriptors ("USB device VID:PID", "interface n class c"),
    /// raises DTR on a CDC control interface (SET_CONTROL_LINE_STATE), and reads every bulk and interrupt IN
    /// endpoint outside a mass-storage interface as data arrives, logging each packet ("IN epN: text | hex")
    /// and each text line ended by CR or LF ("IN epN line: text"), and keeping the bytes in <c>Received</c>; the
    /// reports of a boot-protocol keyboard interface are decoded into the text typed so far ("keyboard typed: ...").
    /// <c>Write "text"</c> sends to the first bulk OUT endpoint outside a mass-storage interface (bulk device or
    /// CDC data); <c>MscReadSector lba</c> reads a 512-byte block through the bulk-only transport (CBW with
    /// SCSI READ(10), data, CSW) and logs its first and last bytes ("MSC LBA n: ...").
    /// </summary>
    public class Concerto_USBTestHost : USBHost, IPeripheral
    {
        public Concerto_USBTestHost(IMachine machine, uint retryMilliseconds = 20, uint retries = 200)
            : base(retryMilliseconds, retries)
        {
            this.machine = machine;
        }

        public void Attach(IUSBDevice device)
        {
            Register(device, new NumberRegistrationPoint<int>(0));
        }

        public void Write(string text)
        {
            if(outPipe == null)
            {
                this.Log(LogLevel.Warning, "no bulk OUT endpoint");
                return;
            }
            outPipe.Write(Encoding.ASCII.GetBytes(text.Replace("\\r", "\r").Replace("\\n", "\n")));
        }

        public void MscReadSector(uint lba)
        {
            if(mscOut == null || mscIn == null)
            {
                this.Log(LogLevel.Warning, "no mass-storage interface");
                return;
            }
            var cbw = new byte[31];
            Encoding.ASCII.GetBytes("USBC").CopyTo(cbw, 0);
            BitConverter.GetBytes(++tag).CopyTo(cbw, 4);
            BitConverter.GetBytes(512u).CopyTo(cbw, 8);
            cbw[12] = 0x80;                 // data in
            cbw[14] = 10;                   // command length
            cbw[15] = 0x28;                 // READ(10)
            cbw[17] = (byte)(lba >> 24);
            cbw[18] = (byte)(lba >> 16);
            cbw[19] = (byte)(lba >> 8);
            cbw[20] = (byte)lba;
            cbw[23] = 1;                    // one block
            mscOut.Write(cbw);
            mscIn.ReadAtLeast(512, data =>
            {
                if(data == null)
                {
                    return;
                }
                this.Log(LogLevel.Info, "MSC LBA {0}: {1} .. {2}", lba, Hex(data.Take(16)), Hex(data.Skip(510).Take(2)));
                mscIn.ReadAtLeast(13, csw =>
                {
                    var status = csw != null && csw.Length >= 13 ? csw[12] : -1;
                    this.Log(LogLevel.Info, "MSC CSW status {0}", status);
                });
            });
        }

        public string Received => Encoding.ASCII.GetString(received.ToArray());

        public void Reset()
        {
            received.Clear();
        }

        protected override void DeviceEnumerated(IUSBConnection conn)
        {
            var ep0 = conn.ConnectEndpointSetup(0);
            if(ep0 == null)
            {
                return;
            }
            ep0.ReadDeviceDescriptor(device =>
            {
                this.Log(LogLevel.Info, "USB device {0:X4}:{1:X4} class {2}", device.VendorId, device.ProductId, device.Class);
                ep0.ReadConfigurationDescriptor(0, res =>
                {
                    var (_, descs) = res;
                    foreach(var (iface, items) in IDescriptor.EnumerateInterfaceDescriptors(descs))
                    {
                        var endpoints = items.OfType<EndpointDescriptor>().ToArray();
                        this.Log(LogLevel.Info, "interface {0} class {1} subclass {2} protocol {3}, endpoints {4}", iface.Number,
                                 iface.Class, iface.Subclass, iface.Protocol,
                                 string.Join(" ", endpoints.Select(e => string.Format("{0}{1}:{2}", e.EndpointNumber, e.Direction == EndpointDirection.In ? "in" : "out", e.Attributes & 3))));
                        var msc = iface.Class == 0x08;
                        foreach(var e in endpoints)
                        {
                            var type = e.Attributes & 3;
                            if(e.Direction == EndpointDirection.In && (type == 2 || type == 3))
                            {
                                var pipe = conn.ConnectEndpointRead(e.EndpointNumber);
                                if(pipe == null)
                                {
                                    continue;
                                }
                                if(msc)
                                {
                                    mscIn = pipe;
                                }
                                else
                                {
                                    Listen(pipe, e.EndpointNumber, iface.Class == 3 && iface.Protocol == 1);
                                }
                            }
                            else if(e.Direction == EndpointDirection.Out && type == 2)
                            {
                                var pipe = conn.ConnectEndpointWrite(e.EndpointNumber);
                                if(msc)
                                {
                                    mscOut = pipe;
                                }
                                else if(outPipe == null)
                                {
                                    outPipe = pipe;
                                }
                            }
                        }
                        if(iface.Class == (byte)USBClassCode.CommunicationsCDCControl)
                        {
                            ep0.CDCControlLineState(iface.Number, rts: true, dtr: true, () => this.Log(LogLevel.Info, "CDC DTR set"));
                        }
                    }
                    this.Log(LogLevel.Info, "USB configured");
                });
            });
        }

        private void Listen(IUSBPipeRead pipe, byte endpoint, bool keyboard)
        {
            var line = new StringBuilder();
            var typed = new StringBuilder();
            var down = new HashSet<byte>();
            void Drain()
            {
                while(pipe.TryRead(out var data))
                {
                    received.AddRange(data);
                    var text = new string(data.Select(b => b >= 0x20 && b < 0x7F ? (char)b : '.').ToArray());
                    this.Log(LogLevel.Info, "IN ep{0}: {1} | {2}", endpoint, text, Hex(data));
                    if(keyboard && data.Length == 8)
                    {
                        // boot-protocol keyboard report: modifiers, reserved, six key usages
                        var shift = (data[0] & 0x22) != 0;
                        var now = new HashSet<byte>(data.Skip(2).Where(k => k != 0));
                        foreach(var k in now.Where(k => !down.Contains(k)))
                        {
                            var c = KeyChar(k, shift);
                            if(c != null)
                            {
                                typed.Append(c);
                                this.Log(LogLevel.Info, "keyboard typed: {0}", typed);
                            }
                        }
                        down = now;
                        continue;
                    }
                    foreach(var b in data)
                    {
                        if(b == '\r' || b == '\n')
                        {
                            if(line.Length > 0)
                            {
                                this.Log(LogLevel.Info, "IN ep{0} line: {1}", endpoint, line);
                            }
                            line.Clear();
                        }
                        else if(b >= 0x20 && b < 0x7F)
                        {
                            line.Append((char)b);
                        }
                    }
                }
            }
            // read after the firmware's register write has completed, as a polling host would
            pipe.NewPacket += () => machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => Drain());
            Drain();
        }

        private static char? KeyChar(byte usage, bool shift)
        {
            if(usage >= 0x04 && usage <= 0x1D)
            {
                return (char)((shift ? 'A' : 'a') + usage - 0x04);
            }
            if(usage >= 0x1E && usage <= 0x27)
            {
                return (shift ? "!@#$%^&*()" : "1234567890")[usage - 0x1E];
            }
            const string plain = "\n\0\b\t -=[]\\#;'`,./";
            const string shifted = "\n\0\b\t _+{}|~:\"~<>?";
            if(usage >= 0x28 && usage < 0x28 + plain.Length)
            {
                var c = (shift ? shifted : plain)[usage - 0x28];
                return c == '\0' ? (char?)null : c;
            }
            return null;
        }

        private static string Hex(IEnumerable<byte> data) => string.Join(" ", data.Select(b => b.ToString("X2")));

        private readonly IMachine machine;
        private readonly List<byte> received = new List<byte>();
        private IUSBPipeWrite? outPipe, mscOut;
        private IUSBPipeRead? mscIn;
        private uint tag;
    }
}
