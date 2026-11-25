//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// SPI (SLAU846 chapter 27): CLKSEL (BUSCLK, MFCLK, LFCLK) / CLKDIV, bit rate = clock / (2
    /// (SCR + 1)). CTL0: DSS (4-16 bit frames), FRF (Motorola 3/4-wire, TI, Microwire), SPO/SPH,
    /// CSSEL, PACKEN (two frames per 32-bit FIFO access for frames up to 8 bits). CTL1: ENABLE, CP
    /// (controller), LBM loopback, MSB first, parity (PTEN/PREN/PES: parity bit appended,
    /// PER on mismatch), REPEATTX (resend the last frame), CDENABLE/CDMODE (stored).
    /// 4-entry FIFOs. Controller: a frame written to TXDATA is shifted (frame bits / bit rate) to
    /// the attached ISPIPeripheral (bytes, MSB first; two transfers above 8 bits) or looped back;
    /// the answer enters the RX FIFO; FinishTransmission when the TX FIFO runs empty (CS released).
    /// Peripheral mode: <see cref="PeripheralTransfer"/> clocks one frame in and returns the TX
    /// FIFO head (TXFIFO_UNF when empty). STAT: TFE, TNF, RFE, RNF, BUSY.
    /// CPU_INT: RXFIFO_OVF 0, PER 1, RTOUT 2, RX 3 (RX FIFO reached IFLS.RXIFLSEL), TX 4 (TX FIFO
    /// fell through TXIFLSEL), TXEMPTY 5, IDLE 6, DMA_DONE_RX 7, DMA_DONE_TX 8, TXFIFO_UNF 9,
    /// RXFULL 10. DMA_TRIG_RX (0x1050, EVENT1: RX, RTOUT) and DMA_TRIG_TX (0x1080, EVENT2: TX) as
    /// levels.
    /// </summary>
    public class MSPM0_SPI : MSPM0_Peripheral, IPeripheralContainer<ISPIPeripheral, NullRegistrationPoint>
    {
        public MSPM0_SPI(IMachine machine, int powerDomain = 1) : base(machine, 0x2000, powerDomain)
        {
            container = new NullRegistrationPointContainerHelper<ISPIPeripheral>(machine, this);
            shifter = new LimitTimer(machine.ClockSource, 1000000000, this, "spi", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            shifter.LimitReached += ShiftDone;
            Reset();
        }

        public void Register(ISPIPeripheral peripheral, NullRegistrationPoint registrationPoint) => container.Register(peripheral, registrationPoint);
        public void Unregister(ISPIPeripheral peripheral) => container.Unregister(peripheral);
        public IEnumerable<NullRegistrationPoint> GetRegistrationPoints(ISPIPeripheral peripheral) => container.GetRegistrationPoints(peripheral);
        public IEnumerable<IRegistered<ISPIPeripheral, NullRegistrationPoint>> Children => container.Children;

        public double BitRate => SpiClock / (2.0 * ((clkctl & 0x3FF) + 1));

        /// <summary>Peripheral (target) mode: an external controller clocks one frame.</summary>
        public uint PeripheralTransfer(uint mosi)
        {
            if(!Enabled || Controller)
            {
                return 0;
            }
            uint miso;
            if(txFifo.Count > 0)
            {
                miso = txFifo.Dequeue();
                TxLevelChanged();
            }
            else
            {
                miso = 0;
                SetRaw(0, 1u << 9);     // TXFIFO_UNF
            }
            PushRx(mosi & FrameMask);
            if(txFifo.Count == 0)
            {
                SetRaw(0, 1u << 5);
            }
            Evaluate();
            return miso;
        }

        public override void RetriggerDma()
        {
            Evaluate();
        }

        public override void OnDmaDone(bool rx)
        {
            SetRaw(0, rx ? 1u << 7 : 1u << 8);
        }

        protected override MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.Dma, MSPM0_EventKind.Dma, MSPM0_EventKind.None };

        protected override void ResetRegisters()
        {
            clkdiv = clksel = 0;
            ctl0 = 0x7;     // 8-bit Motorola 3-wire
            ctl1 = 0x4;     // controller
            clkctl = 0;
            ifls = 0x12;
            txFifo.Clear();
            rxFifo.Clear();
            shifting = false;
            shifter.Enabled = false;
            txAbove = false;
            repeat = 0;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1000: return clkdiv;
            case 0x1004: return clksel;
            case 0x1100: return ctl0;
            case 0x1104: return ctl1;
            case 0x1108: return clkctl;
            case 0x110C: return ifls;
            case 0x1110: return Status;
            case 0x1130: return ReadRx();
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1000: clkdiv = value & 7; break;
            case 0x1004: clksel = value & 0xE; break;
            case 0x1100: ctl0 = value & 0x73FF; break;
            case 0x1104:
                ctl1 = value & 0x3FFFF97F;
                repeat = (int)((ctl1 >> 16) & 0xFF);
                if(Enabled)
                {
                    StartShift();
                }
                Evaluate();
                break;
            case 0x1108: clkctl = value & 0xF00003FF; break;
            case 0x110C: ifls = value & 0x3F; Evaluate(); break;
            case 0x1140:
                if(Packed)
                {
                    WriteTx(value & 0xFFFF);
                    WriteTx(value >> 16);
                }
                else
                {
                    WriteTx(value);
                }
                break;
            }
        }

        private bool Enabled => Bit(ctl1, 0);
        private bool Controller => Bit(ctl1, 2);
        private bool Packed => Bit(ctl0, 7) && Bits <= 8;
        private int Bits => Math.Max(4, (int)(ctl0 & 0x1F) + 1);
        private uint FrameMask => Bits >= 32 ? 0xFFFFFFFF : (1u << Bits) - 1;

        private double SpiClock
        {
            get
            {
                double clk;
                if(Bit(clksel, 1))
                {
                    clk = Clocks?.LFCLK ?? 32768;
                }
                else if(Bit(clksel, 2))
                {
                    clk = Clocks?.MFCLK ?? 4000000;
                }
                else
                {
                    clk = BusClock;
                }
                return clk / ((clkdiv & 7) + 1);
            }
        }

        private uint Status
        {
            get
            {
                var s = 0u;
                if(txFifo.Count == 0)
                {
                    s |= 1;
                }
                if(txFifo.Count < 4)
                {
                    s |= 2;
                }
                if(rxFifo.Count == 0)
                {
                    s |= 4;
                }
                if(rxFifo.Count < 4)
                {
                    s |= 8;
                }
                if(shifting || txFifo.Count > 0)
                {
                    s |= 0x10;
                }
                return s;
            }
        }

        private void WriteTx(uint value)
        {
            if(txFifo.Count >= 4)
            {
                return;
            }
            txFifo.Enqueue(value & FrameMask);
            ClearRaw(0, 1u << 5);
            if(Controller)
            {
                StartShift();
            }
            Evaluate();
        }

        private void StartShift()
        {
            if(shifting || !Enabled || !Controller)
            {
                return;
            }
            if(txFifo.Count == 0)
            {
                if(repeat > 0)
                {
                    repeat--;
                    shiftFrame = lastFrame;
                }
                else
                {
                    return;
                }
            }
            else
            {
                shiftFrame = txFifo.Dequeue();
                lastFrame = shiftFrame;
                TxLevelChanged();
            }
            shifting = true;
            var bits = Bits + (Bit(ctl1, 8) ? 1 : 0);
            shifter.Limit = (ulong)Math.Max(1, Math.Round(bits * 1e9 / Math.Max(1, BitRate)));
            shifter.Value = 0;
            shifter.Enabled = true;
        }

        private void ShiftDone()
        {
            shifting = false;
            uint rx;
            if(Bit(ctl1, 1))
            {
                rx = shiftFrame;
            }
            else
            {
                rx = Exchange(shiftFrame);
            }
            PushRx(rx & FrameMask);
            if(txFifo.Count == 0 && repeat == 0)
            {
                SetRaw(0, 1u << 5);     // TXEMPTY
                SetRaw(0, 1u << 6);     // IDLE
                if(!Bit(ctl1, 1))
                {
                    container.RegisteredPeripheral?.FinishTransmission();
                }
            }
            StartShift();
            Evaluate();
        }

        private uint Exchange(uint frame)
        {
            var dev = container.RegisteredPeripheral;
            if(dev == null)
            {
                return 0;
            }
            var bits = Bits;
            var msb = Bit(ctl1, 4);
            if(!msb)
            {
                frame = Reverse(frame, bits);
            }
            uint result;
            if(bits <= 8)
            {
                result = (uint)(dev.Transmit((byte)(frame << (8 - bits))) >> (8 - bits));
            }
            else
            {
                var hi = dev.Transmit((byte)(frame >> (bits - 8)));
                var lo = dev.Transmit((byte)(frame << (16 - bits)));
                result = (((uint)hi << 8) | lo) >> (16 - bits);
            }
            return msb ? result : Reverse(result, bits);
        }

        private static uint Reverse(uint v, int bits)
        {
            var r = 0u;
            for(var i = 0; i < bits; i++)
            {
                if((v & (1u << i)) != 0)
                {
                    r |= 1u << (bits - 1 - i);
                }
            }
            return r;
        }

        private void PushRx(uint value)
        {
            if(rxFifo.Count >= 4)
            {
                SetRaw(0, 1u << 0);     // RXFIFO_OVF
                return;
            }
            rxFifo.Enqueue(value);
            if(rxFifo.Count == RxLevel)
            {
                SetRaw(0, 1u << 3);
            }
            if(rxFifo.Count == 4)
            {
                SetRaw(0, 1u << 10);
            }
        }

        private uint ReadRx()
        {
            if(rxFifo.Count == 0)
            {
                return 0;
            }
            uint v;
            if(Packed && rxFifo.Count >= 2)
            {
                v = rxFifo.Dequeue() | (rxFifo.Dequeue() << 16);
            }
            else
            {
                v = rxFifo.Dequeue();
            }
            if(rxFifo.Count < RxLevel)
            {
                ClearRaw(0, 1u << 3);
            }
            Evaluate();
            return v;
        }

        private int RxLevel
        {
            get
            {
                switch((ifls >> 3) & 7)
                {
                case 2: return 2;
                case 3: return 3;
                case 4: case 5: return 4;
                default: return 1;
                }
            }
        }

        private int TxLevel
        {
            get
            {
                switch(ifls & 7)
                {
                case 1: return 1;
                case 2: return 2;
                case 3: return 3;
                case 5: return 0;
                default: return 3;
                }
            }
        }

        private void TxLevelChanged()
        {
            var above = txFifo.Count > TxLevel;
            if(txAbove && !above)
            {
                SetRaw(0, 1u << 4);
            }
            txAbove = above;
        }

        private void Evaluate()
        {
            if(txFifo.Count > TxLevel)
            {
                txAbove = true;
            }
            if(Enabled && txFifo.Count <= TxLevel && (Mask(2) & (1u << 4)) != 0)
            {
                SetRaw(2, 1u << 4);
            }
            if(rxFifo.Count >= RxLevel && rxFifo.Count > 0 && (Mask(1) & (1u << 3)) != 0)
            {
                SetRaw(1, 1u << 3);
            }
        }

        private readonly NullRegistrationPointContainerHelper<ISPIPeripheral> container;
        private readonly LimitTimer shifter;
        private readonly Queue<uint> txFifo = new Queue<uint>();
        private readonly Queue<uint> rxFifo = new Queue<uint>();
        private uint clkdiv, clksel, ctl0, ctl1, clkctl, ifls, shiftFrame, lastFrame;
        private bool shifting, txAbove;
        private int repeat;
    }
}
