//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Network;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Network;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// M3 10/100 Ethernet MAC with its integrated PHY (EMAC, 0x40048000, vector 58 = NVIC IRQ 42; SPRUH22
    /// chapter 23, MWare <c>hw_ethernet.h</c>: the Stellaris-style MAC with one data FIFO register). Connect it
    /// to a Renode switch (<c>emulation CreateSwitch "s"</c>, <c>connector Connect sysbus.emac0 s</c>).
    /// <list type="bullet">
    /// <item>Transmit: words written to DATA (0x10) fill the TX FIFO: the first holds the length of the frame
    /// after its 14-byte header (bits 15:0) and the first two frame bytes (bits 31:16), the rest the frame,
    /// little-endian. TR.NEWTX (0x38) sends it while TCTL.TXEN is set (padded to 60 bytes with TCTL.PADEN, the
    /// FCS added by the switch side), then reads 0 and raises RIS.TXEMP.</item>
    /// <item>Receive (RCTL.RXEN): frames to the IA0/IA1 address, broadcast, multicast with RCTL.AMUL, any with
    /// RCTL.PRMS enter the 2 KB RX FIFO as a 2-byte length (frame + FCS + 2), the frame and its FCS, read 32
    /// bits at a time from DATA; NP (0x34) counts frames not yet read out, RIS.RXINT is set while NP is not 0
    /// (IACK clears it only once the FIFO is empty), a frame that does not fit sets RIS.FOV and is dropped. RCTL.RSTFIFO empties the FIFO.</item>
    /// <item>MDIO: MCTL.START (0x20) reads or (WRITE) writes PHY register REGADR at once through MRXD/MTXD and
    /// raises RIS.MDINT. The PHY reports a 100 Mbit/s full-duplex link with auto-negotiation complete (MR1 =
    /// 0x782D); its other registers are stored (MR0 reset bit self-clears).</item>
    /// <item>RIS/IACK (0x00, write 1 to clear) and IM (0x04) drive <c>IRQ</c>. µDMA: GPIO inputs 0/1 are the
    /// done signals of µDMA channels 6/7 (ETH0RX/ETH0TX; software-requested transfers on them complete here)
    /// and pulse <c>IRQ</c>.</item>
    /// </list>
    /// Not modelled: collisions and half duplex, the IEEE 1588 timer support (TS is stored), bad-CRC frames.
    /// </summary>
    public class Concerto_EMAC : IDoubleWordPeripheral, IKnownSize, IMACInterface, IGPIOReceiver
    {
        public Concerto_EMAC(IMachine machine)
        {
            this.machine = machine;
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public event Action<EthernetFrame> FrameReady;

        public MACAddress MAC { get; set; }

        public void Reset()
        {
            ris = im = rctl = tctl = thr = mctl = mdv = mtxd = mrxd = ts = 0;
            ia0 = ia1 = 0;
            MAC = new MACAddress(0);
            txFifo.Clear();
            rxFrames.Clear();
            rxCurrent = null;
            rxBytes = 0;
            Array.Clear(phy, 0, phy.Length);
            phy[0] = 0x3100;    // auto-negotiation, 100 Mbit/s, full duplex
            phy[2] = 0x0015;
            phy[3] = 0x5410;
            phy[4] = 0x01E1;
            phy[5] = 0x41E1;
            phy[6] = 0x0001;
            UpdateInterrupts();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return Ris;
            case 0x04: return im;
            case 0x08: return rctl;
            case 0x0C: return tctl;
            case 0x10: return PopRx();
            case 0x14: return ia0;
            case 0x18: return ia1;
            case 0x1C: return thr;
            case 0x20: return mctl;
            case 0x24: return mdv;
            case 0x2C: return mtxd;
            case 0x30: return mrxd;
            case 0x34: return (uint)Math.Min(63, rxFrames.Count + (rxCurrent != null ? 1 : 0));
            case 0x38: return 0;    // NEWTX: frames leave at once
            case 0x3C: return ts;
            default: return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: ris &= ~value; UpdateInterrupts(); break;
            case 0x04: im = value & 0x7F; UpdateInterrupts(); break;
            case 0x08:
                rctl = value & 0x0F;
                if((value & 0x10) != 0)
                {
                    rxFrames.Clear();
                    rxCurrent = null;
                    rxBytes = 0;
                }
                break;
            case 0x0C: tctl = value & 0x17; break;
            case 0x10: txFifo.Add(value); break;
            case 0x14: ia0 = value; UpdateMac(); break;
            case 0x18: ia1 = value & 0xFFFF; UpdateMac(); break;
            case 0x1C: thr = value & 0x3F; break;
            case 0x20:
                mctl = value & 0xFB;
                if((value & 1) != 0)
                {
                    var reg = (int)((value >> 3) & 0x1F);
                    if((value & 2) != 0)
                    {
                        phy[reg] = (ushort)mtxd;
                        if(reg == 0)
                        {
                            phy[0] &= 0x7FFF;   // RESET self-clears
                        }
                    }
                    else
                    {
                        mrxd = reg == 1 ? 0x782Du : phy[reg];
                    }
                    mctl &= ~1u;
                    ris |= 0x20;    // MDINT
                    UpdateInterrupts();
                }
                break;
            case 0x24: mdv = value & 0xFF; break;
            case 0x2C: mtxd = value & 0xFFFF; break;
            case 0x38:
                if((value & 1) != 0)
                {
                    Transmit();
                }
                break;
            case 0x3C: ts = value & 0xF; break;
            }
        }

        public void ReceiveFrame(EthernetFrame frame)
        {
            if((rctl & 1) == 0)
            {
                return;
            }
            var dst = frame.DestinationMAC;
            var bytes = frame.Bytes;
            var broadcast = dst.IsBroadcast;
            var multicast = (bytes[0] & 1) != 0 && !broadcast;
            if(!(dst.Equals(MAC) || broadcast || (multicast && (rctl & 2) != 0) || (rctl & 4) != 0))
            {
                return;
            }
            // without the FCS (Renode frames may carry one): the FIFO entry ends with a 4-byte FCS field
            var length = bytes.Length;
            if(EthernetFrame.CheckCRC(bytes) && length > 4)
            {
                length -= 4;
            }
            var entry = new byte[2 + length + 4];
            var total = (ushort)entry.Length;
            entry[0] = (byte)total;
            entry[1] = (byte)(total >> 8);
            Array.Copy(bytes, 0, entry, 2, length);
            if(rxBytes + entry.Length > RxFifoSize)
            {
                ris |= 0x08;    // FOV
                UpdateInterrupts();
                return;
            }
            rxFrames.Enqueue(entry);
            rxBytes += entry.Length;
            ris |= 0x01;        // RXINT
            UpdateInterrupts();
        }

        public void OnGPIO(int number, bool value)
        {
            if(value)
            {
                IRQ.Blink();    // µDMA ETH0RX/ETH0TX completion
                UpdateInterrupts();
            }
        }

        private uint PopRx()
        {
            if(rxCurrent == null)
            {
                if(rxFrames.Count == 0)
                {
                    return 0;
                }
                rxCurrent = rxFrames.Dequeue();
                rxOffset = 0;
            }
            uint v = 0;
            for(var i = 0; i < 4; i++)
            {
                if(rxOffset < rxCurrent.Length)
                {
                    v |= (uint)rxCurrent[rxOffset] << (8 * i);
                }
                rxOffset++;
            }
            if(rxOffset >= rxCurrent.Length)
            {
                rxBytes -= rxCurrent.Length;
                rxCurrent = null;
                UpdateInterrupts();
            }
            return v;
        }

        private void Transmit()
        {
            if(txFifo.Count == 0)
            {
                return;
            }
            var stream = new List<byte>();
            foreach(var w in txFifo)
            {
                stream.AddRange(BitConverter.GetBytes(w));
            }
            txFifo.Clear();
            var length = (stream[0] | (stream[1] << 8)) + 14;
            var frame = stream.Skip(2).Take(length).ToList();
            if((tctl & 1) == 0 || frame.Count < 14)
            {
                this.Log(LogLevel.Warning, "frame not sent (transmitter disabled or too short)");
                return;
            }
            while((tctl & 2) != 0 && frame.Count < 60)
            {
                frame.Add(0);
            }
            if(EthernetFrame.TryCreateEthernetFrame(frame.ToArray(), true, out var ethernetFrame))
            {
                FrameReady?.Invoke(ethernetFrame);
            }
            ris |= 0x04;    // TXEMP
            UpdateInterrupts();
        }

        private void UpdateMac()
        {
            var b = new byte[] { (byte)ia0, (byte)(ia0 >> 8), (byte)(ia0 >> 16), (byte)(ia0 >> 24), (byte)ia1, (byte)(ia1 >> 8) };
            MAC = new MACAddress(b.Aggregate(0UL, (a, x) => (a << 8) | x));
        }

        // RXINT stays set while frames wait in the RX FIFO (IACK cannot clear it then)
        private uint Ris => ris | (rxFrames.Count > 0 || rxCurrent != null ? 1u : 0u);

        private void UpdateInterrupts()
        {
            IRQ.Set((Ris & im) != 0);
        }

        private const int RxFifoSize = 2048;

        private readonly IMachine machine;
        private readonly List<uint> txFifo = new List<uint>();
        private readonly Queue<byte[]> rxFrames = new Queue<byte[]>();
        private readonly ushort[] phy = new ushort[32];
        private byte[] rxCurrent;
        private int rxOffset, rxBytes;
        private uint ris, im, rctl, tctl, thr, mctl, mdv, mtxd, mrxd, ts, ia0, ia1;
    }
}
