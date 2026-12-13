//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.DSP56300
{
    /// <summary>
    /// DSP56362 enhanced serial audio interface ESAI (DSP56362 User Manual, chapter 8): X:$FFFFA0-$FFFFBF (bus
    /// 0x07FFFE80, one register per 32-bit word): TX0-TX5 $A0-$A5, TSR $A6, RX0-RX3 $A8-$AB, SAISR $B3, SAICR $B4,
    /// TCR $B5, TCCR $B6, RCR $B7, RCCR $B8, TSMA $B9, TSMB $BA, RSMA $BB, RSMB $BC, port C $BD-$BF (plain).
    ///
    /// Like the ESSI model it steps whole time slots: TDC + 1 (RDC + 1) slots per frame, slot length from TSWS (RSWS).
    /// The word rate is <see cref="WordRate"/> when set, else Fcore / (2 x (PM + 1) x (8 with PSR clear) x (FP + 1))
    /// over the slot length, from TCCR for the transmitter and RCCR for the receiver (TCCR for both with SAICR SYN).
    /// In each transmit slot (slot 0 in normal mode, TSMA/TSMB in network mode) the TX registers of the enabled
    /// transmitters go out (<see cref="Transmitted"/>, <see cref="OutputFile"/>) and TDE is set, TEDE/TODE by the
    /// slot's parity (TUE when they were not all rewritten); in each receive slot the enabled RX registers take the
    /// next frame of <see cref="QueueSample"/> (0 when empty) and RDF, REDF/RODF are set (ROE when RDF was set).
    /// Interrupts: receive $30, even $32, exception $34, last slot $36; transmit $38, even $3A, exception $3C, last
    /// slot $3E (the last-slot requests stay pending until taken). On-demand mode, the clock and frame sync pins and the flags are not modelled.
    /// </summary>
    public class DSP56362_ESAI : IDoubleWordPeripheral, IKnownSize
    {
        public DSP56362_ESAI(IMachine machine, DSP56300_InterruptController controller, long frequency = 100000000)
        {
            this.controller = controller;
            this.frequency = frequency;
            txTimer = new LimitTimer(machine.ClockSource, 1000000000, this, "tx", 0xFFFFFFFF, Direction.Ascending,
                enabled: false, workMode: WorkMode.Periodic, eventEnabled: true);
            rxTimer = new LimitTimer(machine.ClockSource, 1000000000, this, "rx", 0xFFFFFFFF, Direction.Ascending,
                enabled: false, workMode: WorkMode.Periodic, eventEnabled: true);
            txTimer.LimitReached += OnTransmitSlot;
            rxTimer.LimitReached += OnReceiveSlot;
            // the last-slot requests are events: they stay pending until the core takes them (or LIE/the section
            // goes off), as slots are stepped in batches between the core's interrupt checks
            controller.Serviced += vector =>
            {
                if(vector == 0x3E || vector == 0x36)
                {
                    if(vector == 0x3E) { txLast = false; } else { rxLast = false; }
                    Update();
                }
            };
            Reset();
        }

        public long Size => 0x80;

        /// <summary>Slots per second from an external clock (both sections); 0: the internal clocks.</summary>
        public long WordRate
        {
            get => wordRate;
            set
            {
                wordRate = value;
                Schedule();
            }
        }

        /// <summary>When set, every transmitted slot is appended as a line "slot tx0 ... tx5" (hex).</summary>
        public string OutputFile { get; set; }

        /// <summary>A transmitted slot: slot number and TX0-TX5.</summary>
        public event Action<int, uint[]> Transmitted;

        public int TransmittedCount => transmitted.Count;

        /// <summary>TX<paramref name="register"/> of the n-th transmitted slot (0 first).</summary>
        public uint GetTransmitted(int n, int register = 0)
        {
            return n < transmitted.Count ? transmitted[n][register] : 0;
        }

        /// <summary>Queue one received slot: the words for RX0, RX1, RX2, RX3 (missing ones are 0).</summary>
        public void QueueSample(uint rx0, uint rx1 = 0, uint rx2 = 0, uint rx3 = 0)
        {
            input.Enqueue(new[] { rx0 & 0xFFFFFF, rx1 & 0xFFFFFF, rx2 & 0xFFFFFF, rx3 & 0xFFFFFF });
        }

        public void Reset()
        {
            tcr = tccr = rcr = rccr = saicr = 0;
            tsma = tsmb = rsma = rsmb = 0xFFFF;
            Array.Clear(tx, 0, tx.Length);
            Array.Clear(rx, 0, rx.Length);
            Array.Clear(port, 0, port.Length);
            tde = tede = tode = tue = rdf = redf = rodf = roe = txLast = rxLast = false;
            written = readMask = 0;
            txSlot = rxSlot = 0;
            transmitted.Clear();
            input.Clear();
            txTimer.Enabled = rxTimer.Enabled = false;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            var w = (int)(offset >> 2);
            if(w >= 8 && w <= 11)
            {
                var n = w - 8;
                readMask |= 1 << n;
                if((readMask & RxEnabled) == RxEnabled)
                {
                    rdf = redf = rodf = false;
                    if(statusRead)
                    {
                        roe = false;
                    }
                    Update();
                }
                return rx[n];
            }
            switch(w)
            {
            case 0x13:
                statusRead = true;
                return (uint)((rxSlot == 1 ? 1 << 6 : 0) | (roe ? 1 << 7 : 0) | (rdf ? 1 << 8 : 0) | (redf ? 1 << 9 : 0)
                              | (rodf ? 1 << 10 : 0) | (txSlot == 1 ? 1 << 13 : 0) | (tue ? 1 << 14 : 0) | (tde ? 1 << 15 : 0)
                              | (tede ? 1 << 16 : 0) | (tode ? 1 << 17 : 0));
            case 0x14: return saicr;
            case 0x15: return tcr;
            case 0x16: return tccr;
            case 0x17: return rcr;
            case 0x18: return rccr;
            case 0x19: return tsma;
            case 0x1A: return tsmb;
            case 0x1B: return rsma;
            case 0x1C: return rsmb;
            case 0x1D: case 0x1E: case 0x1F: return port[w - 0x1D];
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            value &= 0xFFFFFF;
            var w = (int)(offset >> 2);
            if(w <= 5)
            {
                tx[w] = value;
                written |= 1 << w;
                if((written & TxEnabled) == TxEnabled)
                {
                    TransmitRegistersFull();
                }
                Update();
                return;
            }
            switch(w)
            {
            case 6:                                         // TSR
                skipNext = true;
                TransmitRegistersFull();
                break;
            case 0x14: saicr = value & 0x1C7; Schedule(); break;
            case 0x15:
            {
                var was = TxEnabled != 0;
                tcr = value;
                if((tcr & LIE) == 0)
                {
                    txLast = false;
                }
                if((tcr & PR) != 0 || TxEnabled == 0)
                {
                    tde = tede = tode = tue = txLast = false;
                }
                else if(!was)
                {
                    txSlot = 0;
                }
                Schedule();
                break;
            }
            case 0x16: tccr = value; Schedule(); break;
            case 0x17:
            {
                var was = RxEnabled != 0;
                rcr = value;
                if((rcr & LIE) == 0)
                {
                    rxLast = false;
                }
                if((rcr & PR) != 0 || RxEnabled == 0)
                {
                    rdf = redf = rodf = roe = rxLast = false;
                }
                else if(!was)
                {
                    rxSlot = 0;
                }
                Schedule();
                break;
            }
            case 0x18: rccr = value; Schedule(); break;
            case 0x19: tsma = value & 0xFFFF; break;
            case 0x1A: tsmb = value & 0xFFFF; break;
            case 0x1B: rsma = value & 0xFFFF; break;
            case 0x1C: rsmb = value & 0xFFFF; break;
            case 0x1D: case 0x1E: case 0x1F: port[w - 0x1D] = value; break;
            }
            Update();
        }

        private void TransmitRegistersFull()
        {
            tde = tede = tode = false;
            if(statusRead)
            {
                tue = false;
            }
        }

        private int TxEnabled => (tcr & PR) != 0 ? 0 : (int)(tcr & 0x3F);
        private int RxEnabled => (rcr & PR) != 0 ? 0 : (int)(rcr & 0x0F);

        private static int SlotBits(uint sws)
        {
            switch(sws & 0x1F)
            {
            case 0x00: return 8;
            case 0x04: case 0x01: return 12;
            case 0x08: case 0x05: case 0x02: return 16;
            case 0x0C: case 0x09: case 0x06: case 0x03: return 20;
            case 0x18: case 0x15: case 0x12: case 0x0F: case 0x1F: return 32;
            default: return 24;
            }
        }

        private double Rate(uint ccr, uint cr)
        {
            if(wordRate > 0)
            {
                return wordRate;
            }
            var pm = (ccr & 0xFF) + 1;
            var psr = (ccr & (1u << 8)) != 0 ? 1 : 8;
            var fp = ((ccr >> 14) & 0xF) + 1;
            return frequency / (2.0 * pm * psr * fp) / SlotBits(cr >> 10);
        }

        private void Schedule()
        {
            txTimer.Enabled = false;
            rxTimer.Enabled = false;
            if(TxEnabled != 0)
            {
                txTimer.Value = 0;
                txTimer.Limit = Math.Max(1, (ulong)(1e9 / Rate(tccr, tcr)));
                txTimer.Enabled = true;
            }
            if(RxEnabled != 0)
            {
                var sync = (saicr & SYN) != 0;
                rxTimer.Value = 0;
                rxTimer.Limit = Math.Max(1, (ulong)(1e9 / (sync ? Rate(tccr, tcr) : Rate(rccr, rcr))));
                rxTimer.Enabled = true;
            }
        }

        private static bool SlotOn(uint cr, uint maskA, uint maskB, int slot)
        {
            var network = ((cr >> 8) & 3) == 1;
            return network ? (((maskB << 16 | maskA) >> slot) & 1) != 0 : slot == 0;
        }

        private void OnTransmitSlot()
        {
            var slots = (int)((tccr >> 9) & 0x1F) + 1;
            var network = ((tcr >> 8) & 3) == 1;
            if(network || txSlot == 0)
            {
                if(SlotOn(tcr, tsma, tsmb, txSlot) && !skipNext)
                {
                    if(tde)
                    {
                        tue = true;
                    }
                    var words = (uint[])tx.Clone();
                    transmitted.Add(words);
                    Transmitted?.Invoke(txSlot, words);
                    if(OutputFile != null)
                    {
                        System.IO.File.AppendAllText(OutputFile, $"{txSlot} {string.Join(" ", Array.ConvertAll(words, x => x.ToString("x6")))}\n");
                    }
                }
                skipNext = false;
                // the flags describe the next slot
                var next = txSlot + 1 == slots ? 0 : txSlot + 1;
                tde = true;
                tede = (next & 1) == 0;
                tode = !tede;
                written = 0;
                statusRead = false;
            }
            if(txSlot == slots - 1)
            {
                txLast = true;
            }
            txSlot = txSlot == slots - 1 ? 0 : txSlot + 1;
            Update();
        }

        private void OnReceiveSlot()
        {
            var ccr = (saicr & SYN) != 0 ? tccr : rccr;
            var slots = (int)((ccr >> 9) & 0x1F) + 1;
            if(SlotOn(rcr, rsma, rsmb, rxSlot))
            {
                if(rdf)
                {
                    roe = true;
                }
                var words = input.Count > 0 ? input.Dequeue() : new uint[4];
                for(var i = 0; i < 4; i++)
                {
                    if((RxEnabled & (1 << i)) != 0)
                    {
                        rx[i] = words[i];
                    }
                }
                rdf = true;
                redf = (rxSlot & 1) == 0;
                rodf = !redf;
                readMask = 0;
            }
            if(rxSlot == slots - 1)
            {
                rxLast = true;
            }
            rxSlot = rxSlot == slots - 1 ? 0 : rxSlot + 1;
            Update();
        }

        private void Update()
        {
            controller.SetRequest(0x30, rdf && (rcr & IE) != 0);
            controller.SetRequest(0x32, redf && (rcr & EDIE) != 0);
            controller.SetRequest(0x34, roe && (rcr & EIE) != 0);
            controller.SetRequest(0x36, rxLast && (rcr & LIE) != 0);
            controller.SetRequest(0x38, tde && (tcr & IE) != 0);
            controller.SetRequest(0x3A, tede && (tcr & EDIE) != 0);
            controller.SetRequest(0x3C, tue && (tcr & EIE) != 0);
            controller.SetRequest(0x3E, txLast && (tcr & LIE) != 0);
        }

        private uint tcr, tccr, rcr, rccr, saicr, tsma, tsmb, rsma, rsmb;
        private readonly uint[] tx = new uint[6];
        private readonly uint[] rx = new uint[4];
        private readonly uint[] port = new uint[3];
        private bool tde, tede, tode, tue, rdf, redf, rodf, roe, statusRead, skipNext, txLast, rxLast;
        private int written, readMask, txSlot, rxSlot;
        private long wordRate;
        private readonly List<uint[]> transmitted = new List<uint[]>();
        private readonly Queue<uint[]> input = new Queue<uint[]>();
        private readonly LimitTimer txTimer;
        private readonly LimitTimer rxTimer;
        private readonly long frequency;
        private readonly DSP56300_InterruptController controller;

        private const uint SYN = 1u << 6;
        private const uint PR = 1u << 19;
        private const uint EIE = 1u << 20;
        private const uint EDIE = 1u << 21;
        private const uint IE = 1u << 22;
        private const uint LIE = 1u << 23;
    }
}
