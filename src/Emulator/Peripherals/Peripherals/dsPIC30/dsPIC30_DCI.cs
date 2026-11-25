//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC30F data converter interface (codec serial port) at 0x0240: DCICON1-3, DCISTAT, TSCON,
    /// RSCON, RXBUF0-3, TXBUF0-3.
    ///
    /// A frame has COFSG + 1 time slots of WS + 1 bits. In master mode (COFSD = 0, CSCKD = 0) the bit
    /// clock is Fcy / (2 (BCG + 1)) and frames follow at that rate; with an external frame sync
    /// (COFSD = 1) each rising edge of GPIO input 0 (COFS) is a frame. In every slot enabled in TSCON
    /// the next TXBUF word is sent (<see cref="WordTransmitted"/>), in every slot enabled in RSCON
    /// the next received word (<see cref="QueueReceive"/>, or the transmitted word with DLOOP) is
    /// stored. After BLEN + 1 words the buffers swap, RFUL/TMPTY set and IRQ is raised; an
    /// unread receive buffer sets ROV, an unwritten transmit buffer TUNF (UNFM: repeat the last word
    /// instead of 0). SLOT shows the current slot. COFSM (multichannel, I2S, AC'97) only changes the
    /// frame-sync shape on the wire, which is not modelled.
    /// </summary>
    public class dsPIC30_DCI : dsPIC30_Sfr, IGPIOReceiver
    {
        public dsPIC30_DCI(IMachine machine, dsPIC30_SystemControl system = null, ulong frequency = 30000000) : base(machine, 0x20)
        {
            this.system = system;
            this.frequency = frequency;
            IRQ = new GPIO();
            frameTimer = new LimitTimer(machine.ClockSource, 1000000000, this, "dci", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            frameTimer.LimitReached += Frame;
            Reset();
        }

        public GPIO IRQ { get; }

        /// <summary>A word left the DCI in a transmit slot: (slot, word).</summary>
        public event Action<int, ushort> WordTransmitted;

        /// <summary>Queue a word arriving on CSDI for the next enabled receive slot.</summary>
        public void QueueReceive(ushort word)
        {
            input.Enqueue(word);
        }

        public double FrameRate
        {
            get
            {
                var bitClock = (double)Fcy / (2.0 * ((con3 & 0xFFF) + 1));
                var bits = (((con2 >> 5) & 0xF) + 1) * ((con2 & 0xF) + 1);
                return bitClock / bits;
            }
        }

        public override void Reset()
        {
            con1 = con2 = con3 = 0;
            tscon = rscon = 0;
            Array.Clear(txbuf, 0, 4);
            Array.Clear(rxbuf, 0, 4);
            Array.Clear(rxShadow, 0, 4);
            txWritten = false;
            rxRead = true;
            words = 0;
            slot = 0;
            status = 0x0001;    // TMPTY
            lastTx = 0;
            input.Clear();
            frameTimer.Enabled = false;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0 && value && Enabled && (con1 & 0x0100) != 0)
            {
                Frame();
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return con1;
            case 0x02: return con2;
            case 0x04: return con3;
            case 0x06: return (ushort)(status | (slot << 8));
            case 0x08: return tscon;
            case 0x0C: return rscon;
            default:
                if(offset >= 0x10 && offset < 0x18)
                {
                    var i = (int)(offset - 0x10) / 2;
                    if(i == Blen - 1)
                    {
                        rxRead = true;
                        status &= unchecked((ushort)~0x0004);   // RFUL clears when the last word is read
                    }
                    return rxbuf[i];
                }
                return offset >= 0x18 && offset < 0x20 ? txbuf[(offset - 0x18) / 2] : (ushort)0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00: con1 = (ushort)(Merge(con1, value, mask) & 0xAFE3); Apply(); break;
            case 0x02: con2 = (ushort)(Merge(con2, value, mask) & 0x0DEF); Apply(); break;
            case 0x04: con3 = (ushort)(Merge(con3, value, mask) & 0x0FFF); Apply(); break;
            case 0x06: status &= (ushort)~(~value & mask & 0x000A); break;     // TUNF, ROV cleared by software
            case 0x08: tscon = Merge(tscon, value, mask); break;
            case 0x0C: rscon = Merge(rscon, value, mask); break;
            default:
                if(offset >= 0x18 && offset < 0x20)
                {
                    txbuf[(offset - 0x18) / 2] = Merge(txbuf[(offset - 0x18) / 2], value, mask);
                    txWritten = true;
                    status &= unchecked((ushort)~0x0001);
                }
                break;
            }
        }

        private bool Enabled => (con1 & 0x8000) != 0;
        private int Blen => ((con2 >> 10) & 3) + 1;
        private ulong Fcy => system?.CpuFrequency ?? frequency;

        private void Apply()
        {
            frameTimer.Enabled = false;
            if(!Enabled || (con1 & 0x0100) != 0)
            {
                return;
            }
            frameTimer.Limit = (ulong)Math.Max(1, Math.Round(1e9 / FrameRate));
            frameTimer.Value = 0;
            frameTimer.Enabled = true;
        }

        private void Frame()
        {
            var slots = ((con2 >> 5) & 0xF) + 1;
            var wordMask = (ushort)((1 << ((con2 & 0xF) + 1)) - 1);
            for(var s = 0; s < slots; s++)
            {
                slot = s;
                var transmit = (tscon & (1 << s)) != 0;
                var receive = (rscon & (1 << s)) != 0;
                if(!transmit && !receive)
                {
                    continue;
                }
                var index = words % Blen;
                if(index == 0)
                {
                    BlockStart();
                }
                ushort sent = 0;
                if(transmit)
                {
                    sent = blockHasData ? txShadow[index] : ((con1 & 0x0080) != 0 ? lastTx : (ushort)0);
                    sent &= wordMask;
                    lastTx = sent;
                    WordTransmitted?.Invoke(s, sent);
                }
                if(receive)
                {
                    rxShadow[index] = (con1 & 0x0800) != 0 ? sent : (ushort)((input.Count > 0 ? input.Dequeue() : 0) & wordMask);
                }
                words++;
                if(words % Blen == 0)
                {
                    BufferBoundary();
                }
            }
        }

        // a block starts: the words written to TXBUF since the last block go out now
        private void BlockStart()
        {
            blockHasData = txWritten;
            if(txWritten)
            {
                Array.Copy(txbuf, txShadow, 4);
            }
            else
            {
                status |= 0x0002;        // TUNF
            }
            txWritten = false;
        }

        private void BufferBoundary()
        {
            // receive side: the shadow becomes visible
            if(!rxRead)
            {
                status |= 0x0008;        // ROV
            }
            Array.Copy(rxShadow, rxbuf, 4);
            rxRead = false;
            status |= 0x0004;            // RFUL
            status |= 0x0001;            // TMPTY: TXBUF may be written for the next block
            IRQ.Blink();
        }

        private ushort con1, con2, con3, tscon, rscon, status, lastTx;
        private int words, slot;
        private bool txWritten, rxRead, blockHasData;
        private readonly ushort[] txbuf = new ushort[4];
        private readonly ushort[] txShadow = new ushort[4];
        private readonly ushort[] rxbuf = new ushort[4];
        private readonly ushort[] rxShadow = new ushort[4];
        private readonly Queue<ushort> input = new Queue<ushort>();
        private readonly LimitTimer frameTimer;
        private readonly dsPIC30_SystemControl system;
        private readonly ulong frequency;
    }
}
