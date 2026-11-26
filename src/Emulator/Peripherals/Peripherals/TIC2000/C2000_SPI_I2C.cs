//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// SPI, 0x10 words: SPICCR (SPISWRESET 7, CLKPOLARITY 6, SPILBK 4, SPICHAR 3:0), SPICTL
    /// (OVERRUNINTENA 4, CLK_PHASE 3, MASTER 2, TALK 1, SPIINTENA 0), SPISTS (OVERRUN 7, INT 6,
    /// BUFFULL 5), SPIBRR (LSPCLK / (BRR + 1), LSPCLK / 4 for BRR &lt; 3), SPIRXEMU, SPIRXBUF,
    /// SPITXBUF, SPIDAT, 4-level FIFOs (SPIFFTX/RX/CT), SPIPRI.
    ///
    /// Master: writing SPIDAT (or SPITXBUF / the TX FIFO) shifts SPICHAR + 1 bits, left-justified,
    /// MSB first, to the attached <see cref="ISPIPeripheral"/> (one Transmit per byte, two for
    /// 9-16 bits); the received bits land right-justified in SPIRXBUF (INT_FLAG, OVERRUN when one
    /// was unread) or the RX FIFO. Loopback (SPILBK) returns the transmitted data.
    /// Slave: <see cref="SlaveTransfer"/> clocks one character in and returns the TX data.
    /// Interrupts: SPIRXINT (INT_FLAG / OVERRUN, or RX FIFO level), SPITXINT (TX FIFO level).
    /// </summary>
    public class C2000_SPI : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public C2000_SPI(IMachine machine) : base(machine)
        {
            this.machine = machine;
            RXINT = new GPIO();
            TXINT = new GPIO();
            shifter = new LimitTimer(machine.ClockSource, 1000000000, this, "spi", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            shifter.LimitReached += ShiftDone;
            Reset();
        }

        public GPIO RXINT { get; }
        public GPIO TXINT { get; }
        public long Size => 0x20;
        public IC2000_System System { get; set; }
        public int ClockRegister { get; set; } = -1;
        public int ClockBit { get; set; } = -1;

        /// <summary>Bit rate in Hz.</summary>
        public double BitRate
        {
            get
            {
                var lsp = (double)(System?.LspClk ?? 22500000);
                return brr < 3 ? lsp / 4 : lsp / (brr + 1);
            }
        }

        public override void Reset()
        {
            ccr = 0;
            ctl = 0;
            sts = 0;
            brr = 0;
            rxbuf = txbuf = 0;
            dat = 0;
            fftx = 0xA000;
            ffrx = 0x201F;
            ffct = 0;
            pri = 0;
            txPending = false;
            shifting = false;
            txfifo.Clear();
            rxfifo.Clear();
            shifter.Enabled = false;
            rxOn = txOn = false;
        }

        public ushort ReadWord(long offset) => Clocked ? Read((int)(offset >> 1)) : (ushort)0;

        public void WriteWord(long offset, ushort value)
        {
            if(Clocked)
            {
                Write((int)(offset >> 1), value);
            }
        }

        public uint ReadDoubleWord(long offset) => ReadWord(offset) | ((uint)ReadWord(offset + 2) << 16);

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteWord(offset, (ushort)value);
            WriteWord(offset + 2, (ushort)(value >> 16));
        }

        /// <summary>Device used when none is attached (an on-chip loopback, e.g. the F28M35x SERPLOOP).</summary>
        public ISPIPeripheral LoopbackPeer { get; set; }

        /// <summary>Slave mode: the master clocks <paramref name="data"/> in; returns the outgoing character.</summary>
        public ushort SlaveTransfer(ushort data)
        {
            if(Bit(ctl, 2) || !Bit(ccr, 7))
            {
                return 0xFFFF;
            }
            ushort outgoing;
            if(FifoMode && txfifo.Count > 0)
            {
                outgoing = txfifo.Dequeue();
            }
            else
            {
                outgoing = dat;
                if(txPending)
                {
                    dat = txbuf;
                    txPending = false;
                }
            }
            Received((ushort)(data & CharMask));
            return Bit(ctl, 1) ? (ushort)(outgoing >> (16 - Bits)) : (ushort)0xFFFF;
        }

        private bool Clocked => System == null || ClockRegister < 0 || System.ClockEnabled(ClockRegister, ClockBit);
        private int Bits => (ccr & 0xF) + 1;
        private ushort CharMask => (ushort)((1 << Bits) - 1);
        private bool FifoMode => Bit(fftx, 14) && Bit(fftx, 15);

        private ushort Read(int word)
        {
            switch(word)
            {
            case 0x0: return ccr;
            case 0x1: return ctl;
            case 0x2: return (ushort)(sts | (txPending ? 0x20 : 0));
            case 0x4: return brr;
            case 0x6: return FifoMode ? (rxfifo.Count > 0 ? rxfifo.Peek() : (ushort)0) : rxbuf;
            case 0x7:
            {
                ushort v;
                if(FifoMode)
                {
                    v = rxfifo.Count > 0 ? rxfifo.Dequeue() : (ushort)0;
                }
                else
                {
                    v = rxbuf;
                    sts &= 0x003F;      // INT_FLAG and OVERRUN clear on read
                }
                Evaluate();
                return v;
            }
            case 0x8: return txbuf;
            case 0x9: return dat;
            case 0xA: return (ushort)((fftx & 0xE0BF) | (Math.Min(4, txfifo.Count) << 8));
            case 0xB: return (ushort)((ffrx & 0xE0BF) | (Math.Min(4, rxfifo.Count) << 8));
            case 0xC: return ffct;
            case 0xF: return pri;
            default: return 0;
            }
        }

        private void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0x0:
                ccr = (ushort)(value & 0xDF);
                if(!Bit(ccr, 7))
                {
                    sts = 0;
                    shifting = false;
                    shifter.Enabled = false;
                    txPending = false;
                }
                break;
            case 0x1: ctl = (ushort)(value & 0x1F); break;
            case 0x2:
                if(Bit(value, 7))
                {
                    sts &= 0xFF7F;      // OVERRUN: write 1 to clear
                }
                break;
            case 0x4: brr = (ushort)(value & 0x7F); break;
            case 0x8:
                txbuf = value;
                if(FifoMode)
                {
                    if(txfifo.Count < 4)
                    {
                        txfifo.Enqueue(value);
                    }
                    StartMaster();
                }
                else if(shifting)
                {
                    txPending = true;
                }
                else
                {
                    dat = value;
                    StartMaster();
                }
                break;
            case 0x9:
                dat = value;
                if(!FifoMode)
                {
                    StartMaster(true);
                }
                break;
            case 0xA:
                if(Bit(value, 6))
                {
                    fftx &= 0xFF7F;
                    txOn = false;       // TXFFINT sets again (a new interrupt) while TXFFST <= TXFFIL
                }
                if(!Bit(value, 13))
                {
                    txfifo.Clear();
                }
                fftx = (ushort)((fftx & 0x0080) | (value & 0xE03F));
                StartMaster();
                break;
            case 0xB:
                if(Bit(value, 6))
                {
                    ffrx &= 0xFF7F;
                    rxOn = false;       // RXFFINT sets again while RXFFST >= RXFFIL
                }
                if(Bit(value, 14))
                {
                    ffrx &= 0x7FFF;
                }
                if(!Bit(value, 13))
                {
                    rxfifo.Clear();
                }
                ffrx = (ushort)((ffrx & 0x8080) | (value & 0x203F));
                break;
            case 0xC: ffct = (ushort)(value & 0xFF); break;
            case 0xF: pri = (ushort)(value & 0x31); break;
            }
            Evaluate();
        }

        private void StartMaster(bool fromDat = false)
        {
            if(!Bit(ccr, 7) || !Bit(ctl, 2) || shifting)
            {
                return;
            }
            ushort word;
            if(FifoMode)
            {
                if(txfifo.Count == 0)
                {
                    return;
                }
                word = txfifo.Dequeue();
            }
            else
            {
                word = dat;
            }
            shiftWord = word;
            shifting = true;
            shifter.Limit = (ulong)Math.Max(1, Math.Round((Bits + (FifoMode ? (ffct & 0xFF) : 0)) * 1e9 / BitRate));
            shifter.Value = 0;
            shifter.Enabled = true;
        }

        private void ShiftDone()
        {
            shifting = false;
            var bits = Bits;
            var outBits = (ushort)(shiftWord >> (16 - bits));     // left-justified -> right
            ushort inBits;
            if(Bit(ccr, 4))
            {
                inBits = outBits;
            }
            else
            {
                var device = RegisteredPeripheral ?? LoopbackPeer;
                if(bits <= 8)
                {
                    inBits = device?.Transmit((byte)outBits) ?? 0xFF;
                }
                else
                {
                    var hi = device?.Transmit((byte)(outBits >> 8)) ?? 0xFF;
                    var lo = device?.Transmit((byte)outBits) ?? 0xFF;
                    inBits = (ushort)((hi << 8) | lo);
                }
            }
            Received((ushort)(inBits & CharMask));
            if(!FifoMode && txPending)
            {
                dat = txbuf;
                txPending = false;
                StartMaster();
            }
            else if(FifoMode)
            {
                StartMaster();
            }
            if(!shifting && !FifoMode)
            {
                RegisteredPeripheral?.FinishTransmission();
            }
            else if(!shifting && FifoMode && txfifo.Count == 0)
            {
                RegisteredPeripheral?.FinishTransmission();
            }
            Evaluate();
        }

        private void Received(ushort v)
        {
            if(FifoMode)
            {
                if(rxfifo.Count >= 4)
                {
                    ffrx |= 0x8000;
                }
                else
                {
                    rxfifo.Enqueue(v);
                }
            }
            else
            {
                if(Bit(sts, 6))
                {
                    sts |= 0x80;        // OVERRUN
                }
                rxbuf = v;
                sts |= 0x40;            // INT_FLAG
            }
            Evaluate();
        }

        private void Evaluate()
        {
            bool rx, tx;
            if(FifoMode)
            {
                if(rxfifo.Count >= (ffrx & 0x1F) && rxfifo.Count > 0)
                {
                    ffrx |= 0x0080;
                }
                if(txfifo.Count <= (fftx & 0x1F))
                {
                    fftx |= 0x0080;
                }
                rx = Bit(ffrx, 7) && Bit(ffrx, 5);
                tx = Bit(fftx, 7) && Bit(fftx, 5);
            }
            else
            {
                rx = (Bit(sts, 6) && Bit(ctl, 0)) || (Bit(sts, 7) && Bit(ctl, 4));
                tx = false;
            }
            if(rx && !rxOn)
            {
                RXINT.Blink();
            }
            if(tx && !txOn)
            {
                TXINT.Blink();
            }
            rxOn = rx;
            txOn = tx;
        }

        private static bool Bit(uint v, int b) => (v & (1u << b)) != 0;

        private ushort ccr, ctl, sts, brr, rxbuf, txbuf, dat, fftx, ffrx, ffct, pri, shiftWord;
        private bool txPending, shifting, rxOn, txOn;
        private readonly Queue<ushort> txfifo = new Queue<ushort>(), rxfifo = new Queue<ushort>();
        private readonly LimitTimer shifter;
        private readonly IMachine machine;
    }

    /// <summary>
    /// I2C, 0x22 words: I2COAR, I2CIER, I2CSTR, I2CCLKL/H, I2CCNT, I2CDRR, I2CSAR, I2CDXR, I2CMDR,
    /// I2CISRC, I2CEMDR, I2CPSC, I2CFFTX/RX (4-level FIFOs).
    ///
    /// Master transmitter/receiver with the attached <see cref="II2CPeripheral"/>s: STT sends START
    /// and the address (I2CSAR, 7-bit), NACK when nobody answers; with TRX the data bytes come
    /// from I2CDXR or the TX FIFO (XRDY when it can take the next), otherwise they go to I2CDRR
    /// (RRDY) or the RX FIFO. After I2CCNT bytes (non-repeat mode) STP ends with STOP (SCD) or
    /// ARDY is set. Bytes take 9 SCL periods; SCL = module clock / (ICCL + d + ICCH + d), module
    /// clock = SYSCLKOUT / (IPSC + 1), d = 7, 6, 5 for IPSC 0, 1, &gt;1. Digital loopback (DLB)
    /// returns the transmitted bytes. I2CISRC returns the highest-priority pending flag and
    /// clears it. Interrupts: INT1 (basic flags), INT2 (FIFO levels).
    /// </summary>
    public class C2000_I2C : SimpleContainer<II2CPeripheral>, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public C2000_I2C(IMachine machine) : base(machine)
        {
            INT1 = new GPIO();
            INT2 = new GPIO();
            bus = new LimitTimer(machine.ClockSource, 1000000000, this, "i2c", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            bus.LimitReached += () => { var a = pending; pending = null; a?.Invoke(); };
            Reset();
        }

        public GPIO INT1 { get; }
        public GPIO INT2 { get; }
        public long Size => 0x44;
        public IC2000_System System { get; set; }
        public int ClockRegister { get; set; } = -1;
        public int ClockBit { get; set; } = -1;

        public double SclFrequency
        {
            get
            {
                var module = (double)(System?.SysClk ?? 90000000) / ((psc & 0xFF) + 1);
                var d = psc == 0 ? 7 : psc == 1 ? 6 : 5;
                return module / Math.Max(1, clkl + d + clkh + d);
            }
        }

        public override void Reset()
        {
            oar = ier = 0;
            str = 0x0410;   // XSMT, XRDY
            clkl = clkh = 0;
            cnt = 0;
            drr = sar = dxr = 0;
            mdr = 0;
            emdr = 1;
            psc = 0;
            fftx = 0;
            ffrx = 0;
            txfifo.Clear();
            rxfifo.Clear();
            writeBuffer.Clear();
            device = null;
            state = State.Idle;
            pending = null;
            bus.Enabled = false;
            int1On = int2On = false;
            dxrFull = false;
        }

        public ushort ReadWord(long offset) => Clocked ? Read((int)(offset >> 1)) : (ushort)0;

        public void WriteWord(long offset, ushort value)
        {
            if(Clocked)
            {
                Write((int)(offset >> 1), value);
            }
        }

        public uint ReadDoubleWord(long offset) => ReadWord(offset) | ((uint)ReadWord(offset + 2) << 16);

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteWord(offset, (ushort)value);
            WriteWord(offset + 2, (ushort)(value >> 16));
        }

        private bool Clocked => System == null || ClockRegister < 0 || System.ClockEnabled(ClockRegister, ClockBit);
        private bool FifoMode => Bit(fftx, 14);

        private ushort Read(int word)
        {
            switch(word)
            {
            case 0x0: return oar;
            case 0x1: return ier;
            case 0x2: return str;
            case 0x3: return clkl;
            case 0x4: return clkh;
            case 0x5: return cnt;
            case 0x6:
            {
                ushort v;
                if(FifoMode)
                {
                    v = rxfifo.Count > 0 ? rxfifo.Dequeue() : (ushort)0;
                    Continue();
                }
                else
                {
                    v = drr;
                    str &= 0xFFF7;      // RRDY clears on read
                    Continue();
                }
                Evaluate();
                return v;
            }
            case 0x7: return sar;
            case 0x8: return dxr;
            case 0x9: return mdr;
            case 0xA:
            {
                // INTCODE: highest-priority enabled pending flag, which is cleared
                for(var code = 1; code <= 7; code++)
                {
                    var bit = FlagBit(code);
                    if(Bit(str, bit) && Bit(ier, bit))
                    {
                        str &= (ushort)~(1 << bit);
                        Evaluate();
                        return (ushort)code;
                    }
                }
                return 0;
            }
            case 0xB: return emdr;
            case 0xC: return psc;
            case 0x20: return (ushort)((fftx & 0x60BF) | (Math.Min(4, txfifo.Count) << 8));
            case 0x21: return (ushort)((ffrx & 0x20BF) | (Math.Min(4, rxfifo.Count) << 8));
            default: return 0;
            }
        }

        private void Write(int word, ushort value)
        {
            switch(word)
            {
            case 0x0: oar = (ushort)(value & 0x3FF); break;
            case 0x1: ier = (ushort)(value & 0x7F); break;
            case 0x2: str &= (ushort)~(value & 0x3F3F); break;     // write 1 to clear flags
            case 0x3: clkl = value; break;
            case 0x4: clkh = value; break;
            case 0x5: cnt = value; break;
            case 0x7: sar = (ushort)(value & 0x3FF); break;
            case 0x8:
                dxr = (ushort)(value & 0xFF);
                if(FifoMode)
                {
                    if(txfifo.Count < 4)
                    {
                        txfifo.Enqueue(dxr);
                    }
                }
                else
                {
                    dxrFull = true;
                    str &= 0xFFEF;      // XRDY
                }
                Continue();
                break;
            case 0x9: WriteMdr(value); break;
            case 0xB: emdr = (ushort)(value & 1); break;
            case 0xC: psc = (ushort)(value & 0xFF); break;
            case 0x20:
                if(Bit(value, 6))
                {
                    fftx &= 0xFF7F;
                }
                if(!Bit(value, 13))
                {
                    txfifo.Clear();
                }
                fftx = (ushort)((fftx & 0x0080) | (value & 0x603F));
                Continue();
                break;
            case 0x21:
                if(Bit(value, 6))
                {
                    ffrx &= 0xFF7F;
                }
                if(!Bit(value, 13))
                {
                    rxfifo.Clear();
                }
                ffrx = (ushort)((ffrx & 0x0080) | (value & 0x203F));
                break;
            }
            Evaluate();
        }

        private void WriteMdr(ushort value)
        {
            var old = mdr;
            mdr = (ushort)(value & 0xFFFF);
            if(!Bit(mdr, 5))
            {
                // IRS low: module in reset
                str = 0x0410;
                state = State.Idle;
                pending = null;
                bus.Enabled = false;
                device = null;
                return;
            }
            if(Bit(mdr, 13) && Bit(mdr, 10))
            {
                // START (or repeated START)
                Flush();
                remaining = cnt;
                str |= 0x1000;      // BB
                After(1 + 9, SendAddress);
            }
            else if(Bit(mdr, 11) && !Bit(old, 11) && state == State.Waiting)
            {
                After(1, Stop);
            }
        }

        private void SendAddress()
        {
            mdr &= 0xDFFF;      // STT clears
            var address = sar & 0x7F;
            var read = !Bit(mdr, 9);
            if(Bit(mdr, 6))
            {
                device = null;          // loopback: no slave involved
                state = read ? State.Reading : State.Writing;
            }
            else
            {
                device = TryGetByAddress(address, out var d) ? d : null;
                if(device == null)
                {
                    this.Log(LogLevel.Debug, "I2C: no device at 0x{0:X2}", address);
                    str |= 0x0002;      // NACK
                    state = State.Waiting;
                    if(Bit(mdr, 11))
                    {
                        After(1, Stop);
                    }
                    Evaluate();
                    return;
                }
                state = read ? State.Reading : State.Writing;
            }
            str = (ushort)(read ? str & ~0x4000 : str | 0x4000);       // SDIR
            Continue();
            Evaluate();
        }

        /// <summary>Move the transfer on when data / space is available.</summary>
        private void Continue()
        {
            if(pending != null || state == State.Idle || state == State.Waiting)
            {
                return;
            }
            var repeat = Bit(mdr, 7);
            if(!repeat && remaining == 0)
            {
                state = State.Waiting;
                if(Bit(mdr, 11))
                {
                    After(1, Stop);
                }
                else
                {
                    str |= 0x0004;      // ARDY
                }
                Evaluate();
                return;
            }
            if(state == State.Writing)
            {
                ushort b;
                if(FifoMode)
                {
                    if(txfifo.Count == 0)
                    {
                        return;         // clock stretching until data arrives
                    }
                    b = txfifo.Dequeue();
                }
                else
                {
                    if(!dxrFull)
                    {
                        return;
                    }
                    b = dxr;
                    dxrFull = false;
                    str |= 0x0010;      // XRDY: DXR copied to the shift register
                }
                After(9, () =>
                {
                    if(Bit(mdr, 6))
                    {
                        loopbackByte = (byte)b;
                        Deliver((byte)b);
                    }
                    else
                    {
                        writeBuffer.Add((byte)b);
                    }
                    remaining = (ushort)(remaining - 1);
                    Continue();
                    Evaluate();
                });
            }
            else
            {
                var space = FifoMode ? rxfifo.Count < 4 : !Bit(str, 3);
                if(!space)
                {
                    return;
                }
                After(9, () =>
                {
                    byte data = 0xFF;
                    if(Bit(mdr, 6))
                    {
                        data = loopbackByte;
                    }
                    else if(device != null)
                    {
                        var r = device.Read(1);
                        data = r.Length > 0 ? r[0] : (byte)0xFF;
                    }
                    Deliver(data);
                    remaining = (ushort)(remaining - 1);
                    Continue();
                    Evaluate();
                });
            }
        }

        private void Deliver(byte data)
        {
            if(FifoMode)
            {
                if(rxfifo.Count < 4)
                {
                    rxfifo.Enqueue(data);
                }
            }
            else
            {
                if(Bit(str, 3))
                {
                    str |= 0x0800;      // RSFULL (overrun)
                }
                drr = data;
                str |= 0x0008;          // RRDY
            }
        }

        private void Stop()
        {
            Flush();
            device?.FinishTransmission();
            device = null;
            state = State.Idle;
            mdr &= unchecked((ushort)~((1 << 11) | (1 << 10)));      // STP and MST clear
            str = (ushort)((str & ~0x1000) | 0x0020);                 // BB clear, SCD
            Evaluate();
        }

        private void Flush()
        {
            if(writeBuffer.Count > 0 && device != null)
            {
                device.Write(writeBuffer.ToArray());
            }
            writeBuffer.Clear();
        }

        private void After(int bits, Action action)
        {
            pending = action;
            bus.Enabled = false;
            bus.Limit = (ulong)Math.Max(1, Math.Round(bits * 1e9 / Math.Max(1, SclFrequency)));
            bus.Value = 0;
            bus.Enabled = true;
        }

        private static int FlagBit(int code)
        {
            // INTCODE 1 ARBL(0), 2 NACK(1), 3 ARDY(2), 4 RRDY(3), 5 XRDY(4), 6 SCD(5), 7 AAS(6 in IER, 9 in STR)
            return code == 7 ? 9 : code - 1;
        }

        private void Evaluate()
        {
            var flags = (ushort)(str & 0x003F) | (Bit(str, 9) ? 0x40 : 0);
            var i1 = (flags & ier) != 0;
            if(FifoMode)
            {
                if(rxfifo.Count >= (ffrx & 0x1F) && rxfifo.Count > 0)
                {
                    ffrx |= 0x0080;
                }
                if(txfifo.Count <= (fftx & 0x1F))
                {
                    fftx |= 0x0080;
                }
            }
            var i2 = FifoMode && ((Bit(ffrx, 7) && Bit(ffrx, 5)) || (Bit(fftx, 7) && Bit(fftx, 5)));
            if(i1 && !int1On)
            {
                INT1.Blink();
            }
            if(i2 && !int2On)
            {
                INT2.Blink();
            }
            int1On = i1;
            int2On = i2;
        }

        private static bool Bit(uint v, int b) => (v & (1u << b)) != 0;

        private enum State { Idle, Writing, Reading, Waiting }

        private ushort oar, ier, str, clkl, clkh, cnt, drr, sar, dxr, mdr, emdr, psc, fftx, ffrx, remaining;
        private bool int1On, int2On, dxrFull;
        private byte loopbackByte;
        private State state;
        private Action pending;
        private II2CPeripheral device;
        private readonly List<byte> writeBuffer = new List<byte>();
        private readonly Queue<ushort> txfifo = new Queue<ushort>(), rxfifo = new Queue<ushort>();
        private readonly LimitTimer bus;
    }
}
