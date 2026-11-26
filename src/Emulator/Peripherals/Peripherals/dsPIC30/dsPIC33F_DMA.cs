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
    ///
    /// dsPIC33E layout (<c>layout33e</c>, at 0x0B00): 15 channels 16 bytes apart (DMAxCON, DMAxREQ with
    /// an 8-bit IRQSEL, DMAxSTAL/STAH, DMAxSTBL/STBH: 24-bit data-space addresses, any RAM or EDS, DMAxPAD,
    /// DMAxCNT 14-bit), then DMAPWC (+0xF0), DMARQC, DMAPPS (ping-pong state), DMALCA (last channel),
    /// DSADRL/DSADRH.
    /// </summary>
    public class dsPIC33F_DMA : dsPIC30_Sfr, INumberedGPIOOutput
    {
        public dsPIC33F_DMA(IMachine machine, dsPIC30_InterruptController intc, uint dmaRamBase = 0x4000, uint dmaRamSize = 0x800,
            bool layout33e = false)
            : base(machine, layout33e ? 0xFC : 0x66)
        {
            this.layout33e = layout33e;
            Channels = layout33e ? 15 : 8;
            con = new ushort[Channels]; req = new ushort[Channels]; sta = new ushort[Channels]; stb = new ushort[Channels];
            stah = new ushort[Channels]; stbh = new ushort[Channels];
            pad = new ushort[Channels]; cnt = new ushort[Channels]; done = new int[Channels];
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
        public uint BufferAddress(int ch) => layout33e
            ? (Bit(cs1, ch) ? ((uint)stbh[ch] << 16 | stb[ch]) : ((uint)stah[ch] << 16 | sta[ch]))
            : dmaRamBase + (Bit(cs1, ch) ? stb[ch] : sta[ch]);

        public override void Reset()
        {
            Array.Clear(con, 0, Channels);
            Array.Clear(req, 0, Channels);
            Array.Clear(sta, 0, Channels);
            Array.Clear(stb, 0, Channels);
            Array.Clear(pad, 0, Channels);
            Array.Clear(cnt, 0, Channels);
            Array.Clear(stah, 0, Channels);
            Array.Clear(stbh, 0, Channels);
            Array.Clear(done, 0, Channels);
            cs0 = cs1 = 0;
            dsadr = 0;
            for(var i = 0; i < Channels; i++)
            {
                req[i] = layout33e ? (ushort)0xFF : (ushort)0x7F;
            }
        }

        protected override ushort Read(long offset)
        {
            if(layout33e)
            {
                if(offset < 0xF0)
                {
                    var c = (int)(offset / 16);
                    if(c >= Channels)
                    {
                        return 0;
                    }
                    switch(offset % 16)
                    {
                    case 0: return con[c];
                    case 2: return req[c];
                    case 4: return sta[c];
                    case 6: return stah[c];
                    case 8: return stb[c];
                    case 10: return stbh[c];
                    case 12: return pad[c];
                    case 14: return cnt[c];
                    }
                    return 0;
                }
                switch(offset)
                {
                case 0xF0: return cs0;                          // DMAPWC
                case 0xF2: return rqc;                          // DMARQC
                case 0xF4: return cs1;                          // DMAPPS
                case 0xF6: return lastChannel;                  // DMALCA
                case 0xF8: return dsadr;
                case 0xFA: return dsadrh;
                default: return 0;
                }
            }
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
            if(layout33e)
            {
                if(offset >= 0xF0)
                {
                    if(offset == 0xF0)
                    {
                        cs0 &= (ushort)~(~value & mask);
                    }
                    else if(offset == 0xF2)
                    {
                        rqc &= (ushort)~(~value & mask);
                    }
                    return;
                }
                var c = (int)(offset / 16);
                if(c >= Channels)
                {
                    return;
                }
                switch(offset % 16)
                {
                case 0: WriteCon(c, value, mask); break;
                case 2: WriteReq(c, value, mask, 0x80FF); break;
                case 4: sta[c] = Merge(sta[c], value, mask); break;
                case 6: stah[c] = (ushort)(Merge(stah[c], value, mask) & 0xFF); break;
                case 8: stb[c] = Merge(stb[c], value, mask); break;
                case 10: stbh[c] = (ushort)(Merge(stbh[c], value, mask) & 0xFF); break;
                case 12: pad[c] = Merge(pad[c], value, mask); break;
                case 14: cnt[c] = (ushort)(Merge(cnt[c], value, mask) & 0x3FFF); break;
                }
                return;
            }
            if(offset < 0x60)
            {
                var ch = (int)(offset / 12);
                switch(offset % 12)
                {
                case 0: WriteCon(ch, value, mask); break;
                case 2: WriteReq(ch, value, mask, 0x807F); break;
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

        private void WriteCon(int ch, ushort value, ushort mask)
        {
            var was = con[ch];
            con[ch] = (ushort)(Merge(con[ch], value, mask) & 0xF833);
            if(Bit(con[ch], 15) && !Bit(was, 15))
            {
                done[ch] = 0;
                cs1 &= (ushort)~(1 << ch);
            }
        }

        private void WriteReq(int ch, ushort value, ushort mask, ushort valid)
        {
            req[ch] = (ushort)(Merge(req[ch], value, mask) & valid);
            if(Bit(req[ch], 15))
            {
                req[ch] &= 0x7FFF;          // FORCE clears when the transfer starts
                Transfer(ch);
            }
        }

        private void OnSourceEvent(int source)
        {
            for(var ch = 0; ch < Channels; ch++)
            {
                if(Bit(con[ch], 15) && (req[ch] & (layout33e ? 0xFF : 0x7F)) == source)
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
            var address = (BufferAddress(ch) + offsetBytes) & (layout33e ? 0xFFFFFFu : 0xFFFFu);
            if(!layout33e && (address < dmaRamBase || address >= dmaRamBase + dmaRamSize))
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
            dsadrh = (ushort)(address >> 16);
            if(layout33e)
            {
                lastChannel = (ushort)ch;
            }
            else
            {
                cs1 = (ushort)((cs1 & ~0x0F00) | (ch << 8));
            }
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

        private ushort cs0, cs1, dsadr, dsadrh, rqc, lastChannel;
        private readonly ushort[] con, req, sta, stb, stah, stbh, pad, cnt;
        private readonly int[] done;
        private readonly uint dmaRamBase, dmaRamSize;
        private readonly bool layout33e;
        private readonly int Channels;
    }
}
