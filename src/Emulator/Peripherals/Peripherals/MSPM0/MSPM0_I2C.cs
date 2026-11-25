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
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// I2C controller and target (SLAU846 chapter 26). Clock: CLKSEL (BUSCLK, MFCLK) / CLKDIV;
    /// SCL = clock / ((1 + MTPR.TPR) x 10); a byte (with its ACK) takes 9 SCL periods.
    /// Controller: MSA (7-bit SADDR, DIR), MCTR BURSTRUN + START/STOP/ACK with MBLEN bytes; the
    /// address goes to the registered <see cref="II2CPeripheral"/> at that address, or to an
    /// MSPM0 I2C target on the same <see cref="Bus"/> name whose SOAR/SOAR2 matches; no answer gives NACK
    /// (MSR.ERR/ADRACK, MNACK). Transmit takes bytes from the 8-entry TX FIFO (the transfer waits
    /// while it is empty), receive fills the RX FIFO (waits while full). MSR: BUSY, ERR, ADRACK,
    /// DATACK, IDLE, BUSBSY, MBCNT. Completion: MTXDONE/MRXDONE, MSTOP when STOP was requested
    /// (otherwise the bus stays held for a repeated start). MCR.LPBK: the controller addresses its
    /// own target side. MFIFOCTL TXTRIG/RXTRIG (levels), FLUSH bits; MFIFOSR counts.
    /// Target: SCTR.ACTIVE, SOAR (OAREN), SOAR2, GENCALL; received bytes enter the target RX FIFO
    /// (SRXDONE, SRXFIFOTRG), reads take the target TX FIFO (STXDONE, STXEMPTY, STX_UNFL with 0xFF
    /// when empty); SSTART/SSTOP; SSR RREQ/TREQ/BUSBSY/ADDRMATCH.
    /// CPU_INT bits as in the header (MRXDONE 0 ... INTR_OVFL 31). DMA_TRIG0 (0x1050, EVENT1) and
    /// DMA_TRIG1 (0x1080, EVENT2) have MRXFIFOTRG 0, MTXFIFOTRG 1, SRXFIFOTRG 2, STXFIFOTRG 3 (levels).
    /// Not modelled: 10-bit addressing on the bus, multi-controller arbitration, SMBus PEC and
    /// time-outs, glitch filters, ACK override.
    /// </summary>
    public class MSPM0_I2C : MSPM0_Peripheral, IPeripheralContainer<II2CPeripheral, NumberRegistrationPoint<int>>, II2CPeripheral
    {
        public MSPM0_I2C(IMachine machine, int powerDomain = 0) : base(machine, 0x2000, powerDomain)
        {
            devices = new SimpleContainerHelper<II2CPeripheral>(machine, this);
            stepper = new LimitTimer(machine.ClockSource, 1000000000, this, "i2c", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            stepper.LimitReached += Step;
            all.Add(this);
            Reset();
        }

        /// <summary>Name of the I2C bus shared with other MSPM0 I2C instances (also across machines); empty: none.</summary>
        public string Bus
        {
            get => bus;
            set => bus = value ?? "";
        }

        public void Register(II2CPeripheral peripheral, NumberRegistrationPoint<int> registrationPoint) => devices.Register(peripheral, registrationPoint);
        public void Unregister(II2CPeripheral peripheral) => devices.Unregister(peripheral);
        public IEnumerable<NumberRegistrationPoint<int>> GetRegistrationPoints(II2CPeripheral peripheral) => devices.GetRegistrationPoints(peripheral);
        public IEnumerable<IRegistered<II2CPeripheral, NumberRegistrationPoint<int>>> Children => devices.Children;

        // ---------------- target side (also used by other controllers on the bus)

        public void Write(byte[] data)
        {
            TargetStart(false);
            foreach(var b in data)
            {
                if(srx.Count >= 8)
                {
                    SetRaw(0, 1u << 29);    // SRX_OVFL
                    continue;
                }
                srx.Enqueue(b);
                SetRaw(0, 1u << 16);        // SRXDONE
                if(srx.Count == 8)
                {
                    SetRaw(0, 1u << 20);
                }
            }
            TargetLevels();
        }

        public byte[] Read(int count = 1)
        {
            TargetStart(true);
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                if(stx.Count > 0)
                {
                    r[i] = stx.Dequeue();
                }
                else
                {
                    r[i] = 0xFF;
                    SetRaw(0, 1u << 28);    // STX_UNFL
                }
                SetRaw(0, 1u << 17);        // STXDONE
            }
            if(stx.Count == 0)
            {
                SetRaw(0, 1u << 21);        // STXEMPTY
            }
            TargetLevels();
            return r;
        }

        public void FinishTransmission()
        {
            if(targetActive)
            {
                targetActive = false;
                SetRaw(0, 1u << 23);        // SSTOP
            }
        }

        /// <summary>Does the target side answer this 7-bit address?</summary>
        public bool AnswersTo(int address)
        {
            if(!Bit(sctr, 0) || !Powered)
            {
                return false;
            }
            if(Bit(soar, 14) && (soar & 0x7F) == address)
            {
                matched = address;
                return true;
            }
            if(Bit(soar2, 7) && (soar2 & 0x7F) == address)
            {
                matched = address;
                return true;
            }
            if(address == 0 && Bit(sctr, 1))
            {
                SetRaw(0, 1u << 24);        // SGENCALL
                matched = 0;
                return true;
            }
            return false;
        }

        public override void RetriggerDma()
        {
            ControllerLevels();
            TargetLevels();
        }

        public override void OnDmaDone(bool rx)
        {
            SetRaw(0, rx ? 1u << 12 : 1u << 11);
        }

        protected override MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.Dma, MSPM0_EventKind.Dma, MSPM0_EventKind.None };

        protected override void ResetRegisters()
        {
            clksel = clkdiv = gfctl = 0;
            timeoutCtl = 0x20002;
            msa = mctr = mcr = 0;
            mtpr = 1;
            mfifoctl = 0;
            soar = 0x4000;      // OAREN (TRM reset values)
            sctr = 0x404;       // SCLKSTRETCH, SWUEN
            soar2 = sackctl = sfifoctl = 0;
            mtx.Clear();
            mrx.Clear();
            stx.Clear();
            srx.Clear();
            busy = holdingBus = false;
            error = 0;
            count = 0;
            stepper.Enabled = false;
            targetActive = false;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1000: return clkdiv;
            case 0x1004: return clksel;
            case 0x1200: return gfctl;
            case 0x1204: return timeoutCtl;
            case 0x1210: return msa;
            case 0x1214: return mctr;
            case 0x1218: return Msr;
            case 0x121C:
            {
                var v = mrx.Count > 0 ? mrx.Dequeue() : (byte)0;
                Continue();
                ControllerLevels();
                return v;
            }
            case 0x1220: return 0;
            case 0x1224: return mtpr;
            case 0x1228: return mcr;
            case 0x1234: return holdingBus || busy ? 0u : 3u;      // SCL, SDA high when idle
            case 0x1238: return mfifoctl;
            case 0x123C: return (uint)mrx.Count | ((uint)(8 - mtx.Count) << 8);
            case 0x1250: return soar;
            case 0x1254: return soar2;
            case 0x1258: return sctr;
            case 0x125C: return Ssr;
            case 0x1260:
            {
                var v = srx.Count > 0 ? srx.Dequeue() : (byte)0;
                TargetLevels();
                return v;
            }
            case 0x1268: return sackctl;
            case 0x126C: return sfifoctl;
            case 0x1270: return (uint)srx.Count | ((uint)(8 - stx.Count) << 8);
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1000: clkdiv = value & 7; break;
            case 0x1004: clksel = value & 0xC; break;
            case 0x1200: gfctl = value; break;
            case 0x1204: timeoutCtl = value; break;
            case 0x1210: msa = value & 0x87FF; break;
            case 0x1214:
                mctr = value & 0x0FFF003F;
                if(Bit(value, 0))
                {
                    StartBurst();
                }
                break;
            case 0x1220:
                if(mtx.Count < 8)
                {
                    mtx.Enqueue((byte)value);
                }
                Continue();
                ControllerLevels();
                break;
            case 0x1224: mtpr = value & 0x7F; break;
            case 0x1228: mcr = value & 0x107; break;
            case 0x1238:
                if(Bit(value, 7))
                {
                    mtx.Clear();
                }
                if(Bit(value, 15))
                {
                    mrx.Clear();
                }
                mfifoctl = value & 0x0707;
                ControllerLevels();
                break;
            case 0x1250: soar = value & 0xC3FF; break;
            case 0x1254: soar2 = value & 0x00FF00FF; break;
            case 0x1258: sctr = value & 0x7FF; break;
            case 0x1264:
                if(stx.Count < 8)
                {
                    stx.Enqueue((byte)value);
                }
                TargetLevels();
                break;
            case 0x1268: sackctl = value & 0x1F; break;
            case 0x126C:
                if(Bit(value, 7))
                {
                    stx.Clear();
                }
                if(Bit(value, 15))
                {
                    srx.Clear();
                }
                sfifoctl = value & 0x0707;
                TargetLevels();
                break;
            }
        }

        // ---------------- controller

        private int Address => (int)((msa >> 1) & 0x7F);
        private bool Receiving => Bit(msa, 0);
        private int Length => (int)((mctr >> 16) & 0xFFF);

        private uint Msr
        {
            get
            {
                var s = 0u;
                if(busy)
                {
                    s |= 1;
                }
                s |= error;
                if(!busy && !holdingBus)
                {
                    s |= 0x20;      // IDLE
                }
                if(busy || holdingBus)
                {
                    s |= 0x40;      // BUSBSY
                }
                s |= (uint)(Length - count) << 16;
                return s;
            }
        }

        private uint Ssr
        {
            get
            {
                var s = 0u;
                if(srx.Count > 0)
                {
                    s |= 1;
                }
                if(targetActive && targetReading)
                {
                    s |= 2 | 0x80;
                }
                if(targetActive && !targetReading)
                {
                    s |= 4;
                }
                if(targetActive)
                {
                    s |= 0x40;
                }
                s |= (uint)(matched & 0x3FF) << 9;
                return s;
            }
        }

        private double ByteTimeNs
        {
            get
            {
                var clk = Bit(clksel, 2) ? (Clocks?.MFCLK ?? 4000000) : BusClock;
                clk /= (clkdiv & 7) + 1;
                var scl = clk / ((1.0 + mtpr) * 10.0);
                return 9e9 / Math.Max(1, scl);
            }
        }

        private void StartBurst()
        {
            if(!Bit(mcr, 0))
            {
                return;
            }
            busy = true;
            error = 0;
            count = 0;
            target = null;
            peer = null;
            if(Bit(mctr, 1))
            {
                SetRaw(0, 1u << 8);     // MSTART
                if(Bit(mcr, 8))
                {
                    peer = AnswersTo(Address) ? this : null;
                }
                else if(devices.TryGetByAddress(Address, out var dev))
                {
                    target = dev;
                }
                else
                {
                    peer = all.FirstOrDefault(p => p != this && p.bus == bus && p.machine == machine && p.AnswersTo(Address))
                        ?? all.FirstOrDefault(p => p != this && bus != "" && p.bus == bus && p.AnswersTo(Address));
                }
                if(target == null && peer == null)
                {
                    Schedule(ByteTimeNs, () =>
                    {
                        error = 0x2 | 0x4;      // ERR, ADRACK
                        busy = false;
                        holdingBus = false;
                        SetRaw(0, 1u << 7);     // MNACK
                        if(Bit(mctr, 2))
                        {
                            SetRaw(0, 1u << 9);
                        }
                    });
                    return;
                }
            }
            holdingBus = true;
            Schedule(ByteTimeNs, () => Continue());
        }

        private void Continue()
        {
            if(!busy || stepper.Enabled)
            {
                return;
            }
            if(count >= Length)
            {
                Finish();
                return;
            }
            if(Receiving)
            {
                if(mrx.Count >= 8)
                {
                    return;         // stalled until the FIFO is read
                }
                Schedule(ByteTimeNs, () =>
                {
                    byte b;
                    if(target != null)
                    {
                        b = target.Read(1).FirstOrDefault();
                    }
                    else
                    {
                        b = peer.Read(1)[0];
                    }
                    mrx.Enqueue(b);
                    count++;
                    if(mrx.Count == 8)
                    {
                        SetRaw(0, 1u << 4);     // MRXFIFOFULL
                    }
                    ControllerLevels();
                    Continue();
                });
            }
            else
            {
                if(mtx.Count == 0)
                {
                    SetRaw(0, 1u << 5);         // MTXEMPTY, waits for data
                    return;
                }
                Schedule(ByteTimeNs, () =>
                {
                    var b = mtx.Dequeue();
                    if(target != null)
                    {
                        target.Write(new[] { b });
                    }
                    else
                    {
                        peer.Write(new[] { b });
                    }
                    count++;
                    if(mtx.Count == 0)
                    {
                        SetRaw(0, 1u << 5);
                    }
                    ControllerLevels();
                    Continue();
                });
            }
        }

        private void Finish()
        {
            busy = false;
            SetRaw(0, Receiving ? 1u : 2u);     // MRXDONE / MTXDONE
            if(Bit(mctr, 2))
            {
                holdingBus = false;
                target?.FinishTransmission();
                peer?.FinishTransmission();
                SetRaw(0, 1u << 9);             // MSTOP
            }
        }

        private void Schedule(double ns, Action a)
        {
            pending = a;
            stepper.Limit = (ulong)Math.Max(1, Math.Round(ns));
            stepper.Value = 0;
            stepper.Enabled = true;
        }

        private void Step()
        {
            stepper.Enabled = false;
            var a = pending;
            pending = null;
            a?.Invoke();
        }

        private void TargetStart(bool reading)
        {
            if(!targetActive || targetReading != reading)
            {
                targetActive = true;
                targetReading = reading;
                SetRaw(0, 1u << 22);            // SSTART
            }
        }

        private void ControllerLevels()
        {
            var txTrig = (int)(mfifoctl & 7);
            var rxTrig = (int)((mfifoctl >> 8) & 7) + 1;
            if(mtx.Count <= txTrig)
            {
                SetRaw(0, 1u << 3);             // MTXFIFOTRG
                if((Mask(1) & 2) != 0)
                {
                    SetRaw(1, 2);
                }
                if((Mask(2) & 2) != 0)
                {
                    SetRaw(2, 2);
                }
            }
            if(mrx.Count >= rxTrig)
            {
                SetRaw(0, 1u << 2);             // MRXFIFOTRG
                if((Mask(1) & 1) != 0)
                {
                    SetRaw(1, 1);
                }
                if((Mask(2) & 1) != 0)
                {
                    SetRaw(2, 1);
                }
            }
        }

        private void TargetLevels()
        {
            var txTrig = (int)(sfifoctl & 7);
            var rxTrig = (int)((sfifoctl >> 8) & 7) + 1;
            if(stx.Count <= txTrig)
            {
                SetRaw(0, 1u << 19);            // STXFIFOTRG
                if((Mask(1) & 8) != 0)
                {
                    SetRaw(1, 8);
                }
                if((Mask(2) & 8) != 0)
                {
                    SetRaw(2, 8);
                }
            }
            if(srx.Count >= rxTrig)
            {
                SetRaw(0, 1u << 18);            // SRXFIFOTRG
                if((Mask(1) & 4) != 0)
                {
                    SetRaw(1, 4);
                }
                if((Mask(2) & 4) != 0)
                {
                    SetRaw(2, 4);
                }
            }
        }

        private string bus = "";
        private readonly SimpleContainerHelper<II2CPeripheral> devices;
        private readonly LimitTimer stepper;
        private readonly Queue<byte> mtx = new Queue<byte>(), mrx = new Queue<byte>(), stx = new Queue<byte>(), srx = new Queue<byte>();
        private uint clksel, clkdiv, gfctl, timeoutCtl, msa, mctr, mcr, mtpr, mfifoctl, soar, soar2, sctr, sackctl, sfifoctl, error;
        private bool busy, holdingBus, targetActive, targetReading;
        private int count, matched;
        private II2CPeripheral target;
        private MSPM0_I2C peer;
        private Action pending;
        private static readonly List<MSPM0_I2C> all = new List<MSPM0_I2C>();
    }
}
