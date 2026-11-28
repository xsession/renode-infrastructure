//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Video
{
    /// <summary>
    /// A MIPI DSI panel: it gets the packets the host sends (data type, virtual channel and payload, with the payload
    /// of a short packet being its one or two data bytes) and answers read requests.
    /// </summary>
    public interface IMipiDsiPanel : IPeripheral
    {
        void HandlePacket(byte dataType, byte virtualChannel, byte[] payload);

        byte[] HandleRead(byte dataType, byte virtualChannel, byte[] payload, int count);
    }

    /// <summary>
    /// STM32H7 DSI host and wrapper (0x000-0x3FF host, 0x400-0x7FF wrapper). Pixels come from the LTDC in video mode,
    /// so this model only carries the command side: the generic packet header (GHCR) and payload (GPDR) registers send
    /// short and long packets to the panel registered on it (<c>display: Video.ST7701 @ dsi0</c>), and short read
    /// packets fill the payload read FIFO. The command and payload FIFOs are always empty (sent at once), the regulator
    /// (WRPCR.REGEN, WISR.RRS) and PLL (WRPCR.PLLEN, WISR.PLLLS) are ready as soon as enabled, WCR.LTDCEN clears itself
    /// (refresh done) and the PHY reports stop state on all lanes. The other registers are stored.
    /// </summary>
    public class STM32H7_DSIHost : IDoubleWordPeripheral, IKnownSize, IRegisterablePeripheral<IMipiDsiPanel, NullRegistrationPoint>
    {
        public STM32H7_DSIHost(IMachine machine)
        {
            this.machine = machine;
            Reset();
        }

        public long Size => 0x1000;

        /// <summary>Packets sent so far (for tests).</summary>
        public int Packets { get; private set; }

        /// <summary>The last packet: data type, then the payload, in hex.</summary>
        public string LastPacket { get; private set; } = "";

        public void Register(IMipiDsiPanel peripheral, NullRegistrationPoint registrationPoint)
        {
            if(panel != null)
            {
                throw new RegistrationException("A panel is already registered on this DSI host.");
            }
            panel = peripheral;
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(IMipiDsiPanel peripheral)
        {
            panel = null;
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[VR / 4] = 0x3133302A;
            payload.Clear();
            readFifo.Clear();
            Packets = 0;
            LastPacket = "";
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset < 0 || offset >= Size)
            {
                return 0;
            }
            switch(offset)
            {
            case GPSR:
                // CMDFE and PWRFE (always empty), PRDFE when there is nothing to read
                return 0x1u | 0x4u | (readFifo.Count == 0 ? 0x10u : 0u);
            case GPDR:
                {
                    uint v = 0;
                    for(var i = 0; i < 4 && readFifo.Count > 0; i++)
                    {
                        v |= (uint)readFifo.Dequeue() << (8 * i);
                    }
                    return v;
                }
            case PSR:
                // PHY not in power down, stop state on the clock lane and both data lanes
                return (1u << 1) | (1u << 2) | (1u << 4) | (1u << 7);
            case WISR:
                {
                    var wrpcr = regs[WRPCR / 4];
                    var v = 0u;
                    if((wrpcr & (1u << 24)) != 0)
                    {
                        v |= 1u << 12; // RRS
                    }
                    if((wrpcr & 1u) != 0)
                    {
                        v |= 1u << 8; // PLLLS
                    }
                    return v;
                }
            case ISR0:
            case ISR1:
                return 0;
            }
            return regs[offset / 4];
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0 || offset >= Size)
            {
                return;
            }
            switch(offset)
            {
            case GPDR:
                for(var i = 0; i < 4; i++)
                {
                    payload.Add((byte)(value >> (8 * i)));
                }
                return;
            case GHCR:
                SendHeader(value);
                return;
            case WCR:
                // LTDCEN starts a refresh (adapted command mode); it is done at once
                regs[WCR / 4] = value & ~(1u << 2);
                return;
            case WIFCR:
                return;
            }
            regs[offset / 4] = value;
        }

        private void SendHeader(uint value)
        {
            var dataType = (byte)(value & 0x3F);
            var channel = (byte)((value >> 6) & 0x3);
            var lsb = (byte)(value >> 8);
            var msb = (byte)(value >> 16);
            byte[] data;
            if(IsLong(dataType))
            {
                var count = lsb | msb << 8;
                data = payload.Take(count).ToArray();
                payload.Clear();
            }
            else
            {
                data = new[] { lsb, msb };
            }
            Packets++;
            LastPacket = $"{dataType:X2}:" + string.Concat(data.Select(b => b.ToString("X2")));
            this.Log(LogLevel.Debug, "DSI packet {0}", LastPacket);

            if(IsRead(dataType))
            {
                // the return packet size was set before with a "set maximum return packet size" (0x37) packet
                var answer = panel?.HandleRead(dataType, channel, data, Math.Max(1, maxReturnSize)) ?? new byte[0];
                foreach(var b in answer)
                {
                    readFifo.Enqueue(b);
                }
                return;
            }
            if(dataType == 0x37)
            {
                maxReturnSize = lsb | msb << 8;
                return;
            }
            panel?.HandlePacket(dataType, channel, data);
        }

        // short packets have the low nibble 0x1-0x8, long ones 0x9-0xE (0x29 generic long write, 0x39 DCS long write)
        private static bool IsLong(byte dataType) => (dataType & 0xF) >= 0x9;

        private static bool IsRead(byte dataType) => dataType == 0x04 || dataType == 0x14 || dataType == 0x24 || dataType == 0x06;

        private IMipiDsiPanel panel;
        private int maxReturnSize = 1;
        private readonly IMachine machine;
        private readonly uint[] regs = new uint[0x1000 / 4];
        private readonly List<byte> payload = new List<byte>();
        private readonly Queue<byte> readFifo = new Queue<byte>();

        private const long VR = 0x00;
        private const long GHCR = 0x6C;
        private const long GPDR = 0x70;
        private const long GPSR = 0x74;
        private const long PSR = 0xB0;
        private const long ISR0 = 0xBC;
        private const long ISR1 = 0xC0;
        private const long WCR = 0x404;
        private const long WISR = 0x40C;
        private const long WIFCR = 0x410;
        private const long WRPCR = 0x430;
    }
}
