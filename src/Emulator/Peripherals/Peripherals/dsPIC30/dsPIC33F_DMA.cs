//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>A peripheral that supplies DMA RAM offsets itself (DMA peripheral indirect addressing).</summary>
    public interface IdsPIC_DmaIndirect
    {
        /// <summary>Offset in words from the channel's start address for the next transfer.</summary>
        int DmaIndirectOffset(int channel);
    }

    /// <summary>
    /// dsPIC33F DMA controller at 0x0380: eight channels (DMAxCON, DMAxREQ, DMAxSTA, DMAxSTB, DMAxPAD,
    /// DMAxCNT, 12 bytes apart), DMACS0, DMACS1, DSADR. DMA RAM is the top 2 KB of data RAM
    /// (<c>dmaRamBase</c>, 0x4000); STA/STB are offsets into it.
    ///
    /// A channel (CHEN) transfers one byte or word (SIZE) per request: its IRQSEL source's interrupt
    /// event from <c>intc</c>, or FORCE. DIR 0: from the peripheral register PAD to DMA RAM, 1: from DMA
    /// RAM to PAD; NULLW also writes 0 to PAD (SPI receive). AMODE 00 post-increments, 01 keeps the
    /// address, 10 peripheral indirect (the peripheral at PAD supplies the offset). After CNT + 1
    /// transfers (and at the half with HALF) the channel's interrupt is raised (outputs 0-7); MODE
    /// one-shot clears CHEN, ping-pong alternates STA/STB (DMACS1.PPST). DMACS1.LSTCH and DSADR
    /// show the last channel and DMA RAM address. Transfers complete at once.
    /// </summary>
    public class dsPIC33F_DMA : dsPIC30_Sfr, INumberedGPIOOutput
    {
        public dsPIC33F_DMA(IMachine machine, dsPIC30_InterruptController intc, uint dmaRamBase = 0x4000, uint dmaRamSize = 0x800)
            : base(machine, 0x66)
        {
            this.dmaRamBase = dmaRamBase;
            this.dmaRamSize = dmaRamSize;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Channels; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            intc.SourceEvent += OnSourceEvent;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>The channel serving the peripheral register at <paramref name="pad"/> (enabled), or -1.</summary>
        public int ChannelFor(ushort pad)
        {
            for(var ch = 0; ch < Channels; ch++)
            {
                if(Bit(con[ch], 15) && this.pad[ch] == pad)
                {
                    return ch;
                }
            }
            return -1;
        }

        /// <summary>Data-space address of the active buffer start of channel <paramref name="ch"/>.</summary>
        public uint BufferAddress(int ch) => dmaRamBase + (Bit(cs1, ch) ? stb[ch] : sta[ch]);

        public override void Reset()
        {
            Array.Clear(con, 0, Channels);
            Array.Clear(req, 0, Channels);
            Array.Clear(sta, 0, Channels);
            Array.Clear(stb, 0, Channels);
            Array.Clear(pad, 0, Channels);
            Array.Clear(cnt, 0, Channels);
            Array.Clear(done, 0, Channels);
            cs0 = cs1 = 0;
            dsadr = 0;
            for(var i = 0; i < Channels; i++)
            {
                req[i] = 0x7F;
            }
        }

        protected override ushort Read(long offset)
        {
            if(offset < 0x60)
            {
                var ch = (int)(offset / 12);
                switch(offset % 12)
                {
                case 0: return con[ch];
                case 2: return req[ch];
                case 4: return sta[ch];
                case 6: return stb[ch];
                case 8: return pad[ch];
                case 10: return cnt[ch];
                }
            }
            switch(offset)
            {
            case 0x60: return cs0;
            case 0x62: return cs1;
            case 0x64: return dsadr;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            if(offset < 0x60)
            {
                var ch = (int)(offset / 12);
                switch(offset % 12)
                {
                case 0:
                {
                    var was = con[ch];
                    con[ch] = (ushort)(Merge(con[ch], value, mask) & 0xF833);
                    if(Bit(con[ch], 15) && !Bit(was, 15))
                    {
                        done[ch] = 0;
                        cs1 &= (ushort)~(1 << ch);
                    }
                    break;
                }
                case 2:
                {
                    req[ch] = (ushort)(Merge(req[ch], value, mask) & 0x807F);
                    if(Bit(req[ch], 15))
                    {
                        req[ch] &= 0x7FFF;          // FORCE clears when the transfer starts
                        Transfer(ch);
                    }
                    break;
                }
                case 4: sta[ch] = (ushort)(Merge(sta[ch], value, mask) & (dmaRamSize - 1)); break;
                case 6: stb[ch] = (ushort)(Merge(stb[ch], value, mask) & (dmaRamSize - 1)); break;
                case 8: pad[ch] = Merge(pad[ch], value, mask); break;
                case 10: cnt[ch] = (ushort)(Merge(cnt[ch], value, mask) & 0x3FF); break;
                }
                return;
            }
            if(offset == 0x60)
            {
                cs0 &= (ushort)~(~value & mask);          // collision flags cleared by software
            }
        }

        private void OnSourceEvent(int source)
        {
            for(var ch = 0; ch < Channels; ch++)
            {
                if(Bit(con[ch], 15) && (req[ch] & 0x7F) == source)
                {
                    Transfer(ch);
                }
            }
        }

        private void Transfer(int ch)
        {
            if(!Bit(con[ch], 15))
            {
                return;
            }
            var isByte = Bit(con[ch], 14);
            var toPeripheral = Bit(con[ch], 13);
            var amode = (con[ch] >> 4) & 3;
            var size = isByte ? 1u : 2u;
            uint offsetBytes;
            if(amode == 2)
            {
                var indirect = machine.SystemBus.WhatPeripheralIsAt(pad[ch]) as IdsPIC_DmaIndirect;
                offsetBytes = indirect != null ? (uint)(indirect.DmaIndirectOffset(ch) * 2) : (uint)(done[ch] * size);
            }
            else if(amode == 1)
            {
                offsetBytes = 0;
            }
            else
            {
                offsetBytes = (uint)(done[ch] * size);
            }
            var address = (BufferAddress(ch) + offsetBytes) & 0xFFFF;
            if(address < dmaRamBase || address >= dmaRamBase + dmaRamSize)
            {
                this.Log(LogLevel.Warning, "DMA{0}: address 0x{1:X4} outside DMA RAM", ch, address);
                return;
            }
            var bus = machine.SystemBus;
            if(toPeripheral)
            {
                if(isByte)
                {
                    bus.WriteByte(pad[ch], bus.ReadByte(address));
                }
                else
                {
                    bus.WriteWord(pad[ch], bus.ReadWord(address));
                }
            }
            else
            {
                if(isByte)
                {
                    bus.WriteByte(address, bus.ReadByte(pad[ch]));
                }
                else
                {
                    bus.WriteWord(address, bus.ReadWord(pad[ch]));
                }
                if(Bit(con[ch], 11))
                {
                    bus.WriteWord(pad[ch], 0);           // NULLW
                }
            }
            dsadr = (ushort)address;
            cs1 = (ushort)((cs1 & ~0x0F00) | (ch << 8));
            done[ch]++;
            var total = cnt[ch] + 1;
            if(Bit(con[ch], 12) && done[ch] == (total + 1) / 2 && total > 1)
            {
                Connections[ch].Blink();                // HALF
            }
            if(done[ch] >= total)
            {
                done[ch] = 0;
                var mode = con[ch] & 3;
                if(!Bit(con[ch], 12))
                {
                    Connections[ch].Blink();
                }
                if((mode & 2) != 0)
                {
                    cs1 ^= (ushort)(1 << ch);           // ping-pong: next buffer
                }
                if((mode & 1) != 0 && ((mode & 2) == 0 || !Bit(cs1, ch)))
                {
                    con[ch] &= 0x7FFF;                   // one-shot (ping-pong: after both buffers)
                }
            }
        }

        private ushort cs0, cs1, dsadr;
        private readonly ushort[] con = new ushort[Channels];
        private readonly ushort[] req = new ushort[Channels];
        private readonly ushort[] sta = new ushort[Channels];
        private readonly ushort[] stb = new ushort[Channels];
        private readonly ushort[] pad = new ushort[Channels];
        private readonly ushort[] cnt = new ushort[Channels];
        private readonly int[] done = new int[Channels];
        private readonly uint dmaRamBase, dmaRamSize;

        private const int Channels = 8;
    }
}
