//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.USB;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Utilities.Packets;

namespace Antmicro.Renode.Peripherals.USB
{
    /// <summary>
    /// Renesas USBFS controller ("RUSB2", RA4M1/RA2/RA4/RA6 full-speed USB) in device mode, as a Renode
    /// <see cref="IUSBDevice"/> (attach it to a USB host, e.g. the test host's <c>Attach</c>).
    /// <list type="bullet">
    /// <item>Registers: SYSCFG (USBE, DPRPU: the host sees the device while both are set), DVSTCTR0 (RHST reads
    /// full speed once connected), CFIFO/D0FIFO/D1FIFO ports with their FIFOSEL (CURPIPE, ISEL, MBW) and FIFOCTR
    /// (BVAL, BCLR, FRDY, DTLN), INTENB0, BRDYENB/NRDYENB/BEMPENB, INTSTS0 (VBINT, RESM, SOFR, DVST, CTRT, the
    /// BEMP/NRDY/BRDY summaries, VBSTS, DVSQ, VALID, CTSQ), BRDYSTS/NRDYSTS/BEMPSTS (write 0 to clear), USBADDR,
    /// USBREQ/USBVAL/USBINDX/USBLENG, DCPCFG, DCPMAXP, DCPCTR (BSTS, CCPL, PID), PIPESEL with PIPECFG/PIPEMAXP/
    /// PIPEPERI of the selected pipe, PIPE1-9CTR (BSTS, INBUFM, ACLRM, PID), PIPE1-5TRE/TRN. Other registers are
    /// storage.</item>
    /// <item>Control transfers on the DCP (pipe 0): a SETUP sets VALID, CTSQ and CTRT; IN data written to the
    /// CFIFO (a full packet or BVAL) goes to the host while PID is BUF and sets BEMP when taken; OUT data is read
    /// from the CFIFO after BRDY; the status stage completes once the firmware sets CCPL (CTSQ back to 0, CTRT).
    /// SET_ADDRESS is handled by the hardware (USBADDR, DVSQ address state, DVST); SET_CONFIGURATION also moves
    /// DVSQ.</item>
    /// <item>Pipes 1-9: an IN pipe's packet (a full packet or BVAL on the D0/D1FIFO) is queued for the host. Once
    /// the host has opened that endpoint the buffer is free again at once (BRDY), so the firmware never waits for
    /// the host's next poll. An OUT packet from the host is delivered while PID is BUF and the buffer is empty (BRDY,
    /// DTLN); with SHTNAK the pipe goes to NAK after a short packet or after TRN packets (PIPEnTRE.TRENB).</item>
    /// <item>Connecting the host signals a bus reset (DVSQ default state, DVST). VBUS is always present. GPIO
    /// output: the USBFS_INT event (to the ICU).</item>
    /// </list>
    /// </summary>
    public class RenesasRA_USBFS : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize, IUSBDevice
    {
        public RenesasRA_USBFS(IMachine machine)
        {
            this.machine = machine;
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 0x408;

        public GPIO IRQ { get; }

        public byte Address => (byte)(regs[USBADDR / 2] & 0x7F);

        public IUSBConnection ConnectUSB() => connection ?? (connection = new Connection(this));

        public bool Attached => (regs[SYSCFG / 2] & 0x11) == 0x11;     // USBE and DPRPU

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[DCPMAXP / 2] = 0x40;
            for(var i = 0; i < PipeCount; i++)
            {
                pipeCfg[i] = 0;
                pipeMaxp[i] = 0x40;
                pipePeri[i] = 0;
                pid[i] = 0;
                tre[i] = 0;
                trn[i] = 0;
                trCount[i] = 0;
                writeBuf[i].Clear();
                readCur[i] = null;
                readPos[i] = 0;
                inQueue[i].Clear();
                outQueue[i].Clear();
                inFull[i] = false;
            }
            flags = 0;
            dvsq = 0;
            ctsq = 0;
            valid = false;
            ccpl = false;
            hostStatus = false;
            addressStatus = false;
            brdySts = nrdySts = bempSts = 0;
            hostPresent = false;
            heldSetup = null;
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            if(IsFifo(offset))
            {
                return FifoRead(FifoPort(offset));
            }
            var w = ReadWord(offset & ~1);
            return (byte)((offset & 1) != 0 ? w >> 8 : w);
        }

        public void WriteByte(long offset, byte value)
        {
            if(IsFifo(offset))
            {
                FifoWrite(FifoPort(offset), new[] { value });
                return;
            }
            var w = ReadStored(offset & ~1);
            w = (offset & 1) != 0 ? (ushort)((w & 0x00FF) | value << 8) : (ushort)((w & 0xFF00) | value);
            WriteWord(offset & ~1, w);
        }

        public uint ReadDoubleWord(long offset)
        {
            if(IsFifo(offset))
            {
                var p = FifoPort(offset);
                return (uint)(FifoRead(p) | FifoRead(p) << 8 | FifoRead(p) << 16 | FifoRead(p) << 24);
            }
            return (uint)(ReadWord(offset) | ReadWord(offset + 2) << 16);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(IsFifo(offset))
            {
                FifoWrite(FifoPort(offset), BitConverter.GetBytes(value));
                return;
            }
            WriteWord(offset, (ushort)value);
            WriteWord(offset + 2, (ushort)(value >> 16));
        }

        public ushort ReadWord(long offset)
        {
            if(IsFifo(offset))
            {
                var p = FifoPort(offset);
                return (ushort)(FifoRead(p) | FifoRead(p) << 8);
            }
            switch(offset)
            {
            case DVSTCTR0:
                return (ushort)((regs[DVSTCTR0 / 2] & ~7) | (hostPresent ? 2 : 0));    // RHST: full speed
            case CFIFOSEL:
            case D0FIFOSEL:
            case D1FIFOSEL:
                return regs[offset / 2];
            case CFIFOCTR:
            case D0FIFOCTR:
            case D1FIFOCTR:
                return FifoCtr(PortOf(offset));
            case INTSTS0:
                return IntSts0();
            case BRDYSTS:
                return brdySts;
            case NRDYSTS:
                return nrdySts;
            case BEMPSTS:
                return bempSts;
            case DCPCTR:
                return PipeCtr(0);
            case PIPECFG:
                return pipeCfg[SelectedPipe];
            case PIPEMAXP:
                return pipeMaxp[SelectedPipe];
            case PIPEPERI:
                return pipePeri[SelectedPipe];
            }
            if(offset >= PIPE1CTR && offset < PIPE1CTR + 18)
            {
                return PipeCtr(1 + (int)(offset - PIPE1CTR) / 2);
            }
            if(offset >= PIPE1TRE && offset < PIPE1TRE + 20)
            {
                var n = 1 + (int)(offset - PIPE1TRE) / 4;
                return (offset & 2) == 0 ? tre[n] : trCount[n];
            }
            return ReadStored(offset);
        }

        public void WriteWord(long offset, ushort value)
        {
            if(IsFifo(offset))
            {
                FifoWrite(FifoPort(offset), new[] { (byte)value, (byte)(value >> 8) });
                return;
            }
            switch(offset)
            {
            case SYSCFG:
                regs[SYSCFG / 2] = value;
                AttachChanged();
                return;
            case CFIFOSEL:
            case D0FIFOSEL:
            case D1FIFOSEL:
                SelectFifo(PortOf(offset), value);
                return;
            case CFIFOCTR:
            case D0FIFOCTR:
            case D1FIFOCTR:
                FifoControl(PortOf(offset), value);
                return;
            case INTSTS0:
                // write 0 to clear VBINT, RESM, SOFR, DVST, CTRT and VALID
                flags &= (ushort)(value | ~0xF800);
                if((value & 0x08) == 0)
                {
                    valid = false;
                }
                Update();
                ReleaseHeldSetup();
                return;
            case BRDYSTS:
                brdySts &= value;
                Update();
                return;
            case NRDYSTS:
                nrdySts &= value;
                Update();
                return;
            case BEMPSTS:
                bempSts &= value;
                Update();
                return;
            case DCPCTR:
                WritePipeCtr(0, value);
                return;
            case PIPECFG:
                pipeCfg[SelectedPipe] = value;
                return;
            case PIPEMAXP:
                pipeMaxp[SelectedPipe] = value;
                return;
            case PIPEPERI:
                pipePeri[SelectedPipe] = value;
                return;
            case INTENB0:
            case BRDYENB:
            case NRDYENB:
            case BEMPENB:
                regs[offset / 2] = value;
                Update();
                return;
            case DCPMAXP:
                regs[offset / 2] = value;
                pipeMaxp[0] = (ushort)(value & 0x7F);
                return;
            }
            if(offset >= PIPE1CTR && offset < PIPE1CTR + 18)
            {
                WritePipeCtr(1 + (int)(offset - PIPE1CTR) / 2, value);
                return;
            }
            if(offset >= PIPE1TRE && offset < PIPE1TRE + 20)
            {
                var n = 1 + (int)(offset - PIPE1TRE) / 4;
                if((offset & 2) == 0)
                {
                    if((value & 0x100) != 0)
                    {
                        trCount[n] = 0;     // TRCLR
                    }
                    tre[n] = (ushort)(value & 0x200);
                }
                else
                {
                    trn[n] = value;
                }
                return;
            }
            if(offset >= 0 && offset < Size)
            {
                regs[offset / 2] = value;
            }
        }

        private ushort ReadStored(long offset) => offset >= 0 && offset < Size ? regs[offset / 2] : (ushort)0;

        private static bool IsFifo(long offset) => offset >= CFIFO && offset < CFIFO + 12;

        private static int FifoPort(long offset) => (int)(offset - CFIFO) / 4;

        private int SelectedPipe => Math.Min(regs[PIPESEL / 2] & 0xF, PipeCount - 1);

        // the pipe a FIFO port is set to (CFIFO, D0FIFO, D1FIFO)
        private int PortPipe(int port) => Math.Min(regs[FifoSel[port] / 2] & 0xF, PipeCount - 1);

        private static int PortOf(long offset) => offset == CFIFOSEL || offset == CFIFOCTR ? 0 : (offset == D0FIFOSEL || offset == D0FIFOCTR ? 1 : 2);

        private static readonly long[] FifoSel = { CFIFOSEL, D0FIFOSEL, D1FIFOSEL };

        private int MaxPacket(int pipe) => pipe == 0 ? (regs[DCPMAXP / 2] & 0x7F) : (pipeMaxp[pipe] & 0x1FF);

        // the pipe transmits (IN): DCP by CFIFOSEL.ISEL, the others by PIPECFG.DIR
        private bool Transmits(int port, int pipe) => pipe == 0 ? (regs[FifoSel[port] / 2] & 0x20) != 0 : (pipeCfg[pipe] & 0x10) != 0;

        private void SelectFifo(int port, ushort value)
        {
            var old = PortPipe(port);
            regs[FifoSel[port] / 2] = value;
            var pipe = PortPipe(port);
            if(old != pipe && old != 0)
            {
                ReleaseIfRead(old);
            }
        }

        private ushort FifoCtr(int port)
        {
            var pipe = PortPipe(port);
            if(pipe == 0 && port != 0)
            {
                return 0;
            }
            int dtln;
            bool frdy;
            if(Transmits(port, pipe))
            {
                frdy = !inFull[pipe];
                dtln = writeBuf[pipe].Count;
            }
            else
            {
                frdy = readCur[pipe] != null;
                dtln = frdy ? readCur[pipe].Length - readPos[pipe] : 0;
            }
            return (ushort)((frdy ? 0x2000 : 0) | (dtln & 0x1FF));
        }

        private void FifoControl(int port, ushort value)
        {
            var pipe = PortPipe(port);
            if(pipe == 0 && port != 0)
            {
                return;
            }
            if((value & 0x4000) != 0)       // BCLR
            {
                if(Transmits(port, pipe))
                {
                    writeBuf[pipe].Clear();
                }
                else if(readCur[pipe] != null)
                {
                    readCur[pipe] = null;
                    DeliverOut(pipe);
                }
            }
            if((value & 0x8000) != 0 && Transmits(port, pipe))     // BVAL
            {
                Commit(pipe);
            }
        }

        private byte FifoRead(int port)
        {
            var pipe = PortPipe(port);
            var cur = readCur[pipe];
            if(cur == null || readPos[pipe] >= cur.Length)
            {
                return 0;
            }
            var b = cur[readPos[pipe]++];
            if(readPos[pipe] == cur.Length && cur.Length == MaxPacket(pipe))
            {
                // a full packet frees the buffer when read out; a short one is released with BCLR
                readCur[pipe] = null;
                DeliverOut(pipe);
            }
            return b;
        }

        private void FifoWrite(int port, byte[] bytes)
        {
            var pipe = PortPipe(port);
            if(!Transmits(port, pipe) || inFull[pipe])
            {
                return;
            }
            var max = MaxPacket(pipe);
            foreach(var b in bytes)
            {
                writeBuf[pipe].Add(b);
                if(writeBuf[pipe].Count >= max)
                {
                    Commit(pipe);
                }
            }
        }

        private void ReleaseIfRead(int pipe)
        {
            var cur = readCur[pipe];
            if(cur != null && readPos[pipe] >= cur.Length && cur.Length == MaxPacket(pipe))
            {
                readCur[pipe] = null;
                DeliverOut(pipe);
            }
        }

        // the firmware finished an IN packet
        private void Commit(int pipe)
        {
            var data = writeBuf[pipe].ToArray();
            writeBuf[pipe].Clear();
            inQueue[pipe].Enqueue(data);
            this.Log(LogLevel.Noisy, "pipe{0}: IN packet, {1} bytes", pipe, data.Length);
            if(pipe != 0 && connection != null && connection.HasPipe(EndpointOf(pipe), true))
            {
                // posted: the buffer is free again at once and the host reads the packet when it polls
                brdySts |= (ushort)(1 << pipe);
                Update();
            }
            else
            {
                inFull[pipe] = true;
            }
            RaiseHost(pipe == 0 ? 0 : EndpointOf(pipe));
        }

        private int EndpointOf(int pipe) => pipeCfg[pipe] & 0xF;

        private int PipeFor(int endpoint, bool input)
        {
            for(var i = 1; i < PipeCount; i++)
            {
                if((pipeCfg[i] & 0xC000) != 0 && (pipeCfg[i] & 0xF) == endpoint && ((pipeCfg[i] & 0x10) != 0) == input)
                {
                    return i;
                }
            }
            return -1;
        }

        private ushort PipeCtr(int pipe)
        {
            var v = pid[pipe] & 3;
            bool bsts;
            if(pipe == 0)
            {
                bsts = (regs[CFIFOSEL / 2] & 0x20) != 0 ? !inFull[0] : readCur[0] != null;
                if(ccpl)
                {
                    v |= 0x04;
                }
            }
            else
            {
                bsts = (pipeCfg[pipe] & 0x10) != 0 ? !inFull[pipe] : readCur[pipe] != null;
                if((pipeCfg[pipe] & 0x10) != 0 && inFull[pipe])
                {
                    v |= 0x4000;    // INBUFM
                }
            }
            if(bsts)
            {
                v |= 0x8000;
            }
            return (ushort)v;
        }

        private void WritePipeCtr(int pipe, ushort value)
        {
            if(pipe != 0 && (value & 0x200) != 0)       // ACLRM: clear the buffers
            {
                writeBuf[pipe].Clear();
                readCur[pipe] = null;
                inQueue[pipe].Clear();
                outQueue[pipe].Clear();
                inFull[pipe] = false;
            }
            pid[pipe] = value & 3;
            if(pipe == 0 && (value & 0x04) != 0)
            {
                SetCcpl();
            }
            if(pid[pipe] == 1)
            {
                DeliverOut(pipe);
                RaiseHost(pipe == 0 ? 0 : EndpointOf(pipe));
            }
        }

        private void SetCcpl()
        {
            if(ctsq == 0)
            {
                return;
            }
            ccpl = true;
            if(hostStatus)
            {
                EndControl();
            }
            RaiseHost(0);
        }

        private void EndControl()
        {
            ctsq = 0;
            ccpl = false;
            hostStatus = false;
            flags |= CTRT;
            Update();
        }

        private void DeliverOut(int pipe)
        {
            if(pid[pipe] != 1 || readCur[pipe] != null || outQueue[pipe].Count == 0)
            {
                return;
            }
            var p = outQueue[pipe].Dequeue();
            readCur[pipe] = p;
            readPos[pipe] = 0;
            brdySts |= (ushort)(1 << pipe);
            if(pipe != 0 && (pipeCfg[pipe] & 0x80) != 0)        // SHTNAK
            {
                var counted = (tre[pipe] & 0x200) != 0 && ++trCount[pipe] >= trn[pipe];
                if(p.Length < MaxPacket(pipe) || counted)
                {
                    pid[pipe] = 0;
                }
            }
            Update();
        }

        private ushort IntSts0()
        {
            var v = flags;
            if((bempSts & regs[BEMPENB / 2]) != 0)
            {
                v |= 0x400;
            }
            if((nrdySts & regs[NRDYENB / 2]) != 0)
            {
                v |= 0x200;
            }
            if((brdySts & regs[BRDYENB / 2]) != 0)
            {
                v |= 0x100;
            }
            v |= 0x80;      // VBSTS
            v |= (ushort)(dvsq << 4);
            if(valid)
            {
                v |= 0x08;
            }
            v |= (ushort)ctsq;
            return v;
        }

        private void Update()
        {
            var active = (IntSts0() & regs[INTENB0 / 2] & 0xFF00) != 0;
            // the ICU latches the event level: pulse it so that a new cause is seen after the handler cleared IR
            IRQ.Unset();
            if(active)
            {
                IRQ.Set();
            }
        }

        private void AttachChanged()
        {
            if(Attached)
            {
                ReleaseHeldSetup();
            }
        }

        private void HostConnected()
        {
            hostPresent = true;
            dvsq = 1;       // default state after the bus reset
            flags |= DVST;
            resetPending = true;
            Update();
        }

        private void ReleaseHeldSetup()
        {
            if(resetPending && (flags & DVST) == 0)
            {
                resetPending = false;
            }
            if(heldSetup != null && Attached && !resetPending)
            {
                var s = heldSetup;
                heldSetup = null;
                HostSetup(s);
            }
        }

        private void HostSetup(byte[] setup)
        {
            if(!Attached || resetPending)
            {
                heldSetup = setup;      // the firmware has not seen the bus reset yet
                return;
            }
            var requestType = setup[0];
            var request = setup[1];
            var value = (ushort)(setup[2] | setup[3] << 8);
            var length = (ushort)(setup[6] | setup[7] << 8);
            writeBuf[0].Clear();
            readCur[0] = null;
            inQueue[0].Clear();
            outQueue[0].Clear();
            inFull[0] = false;
            ccpl = false;
            hostStatus = false;
            pid[0] = 0;     // a SETUP sets the DCP to NAK
            if(requestType == 0x00 && request == 5)
            {
                // SET_ADDRESS is handled by the hardware; the firmware sees the DVST interrupt
                regs[USBADDR / 2] = (ushort)(value & 0x7F);
                dvsq = 2;
                flags |= DVST;
                ctsq = 0;
                addressStatus = true;
                Update();
                RaiseHost(0);
                return;
            }
            addressStatus = false;
            if(requestType == 0x00 && request == 9)
            {
                dvsq = value != 0 ? 3 : 2;
                flags |= DVST;
            }
            regs[USBREQ / 2] = (ushort)(requestType | request << 8);
            regs[USBVAL / 2] = value;
            regs[USBINDX / 2] = (ushort)(setup[4] | setup[5] << 8);
            regs[USBLENG / 2] = length;
            valid = true;
            ctsq = length == 0 ? 5 : ((requestType & 0x80) != 0 ? 1 : 3);
            flags |= CTRT;
            Update();
        }

        private void HostWrites(int endpoint, byte[] data)
        {
            if(endpoint == 0)
            {
                if(data.Length == 0 && (ctsq == 1 || ctsq == 2))
                {
                    // status stage of a control read
                    ctsq = 2;
                    hostStatus = true;
                    if(ccpl)
                    {
                        EndControl();
                    }
                    return;
                }
                if(ctsq != 3)
                {
                    return;
                }
                Split(0, data);
                return;
            }
            var pipe = PipeFor(endpoint, false);
            if(pipe < 0)
            {
                this.Log(LogLevel.Warning, "host wrote to endpoint {0}, which has no OUT pipe", endpoint);
                return;
            }
            Split(pipe, data);
        }

        private void Split(int pipe, byte[] data)
        {
            var max = Math.Max(1, MaxPacket(pipe));
            for(var i = 0; i < data.Length || i == 0; i += max)
            {
                outQueue[pipe].Enqueue(data.Skip(i).Take(max).ToArray());
                if(data.Length == 0)
                {
                    break;
                }
            }
            DeliverOut(pipe);
        }

        private byte[] HostReads(int endpoint)
        {
            if(endpoint == 0)
            {
                if(addressStatus)
                {
                    // the hardware sends the status stage of SET_ADDRESS by itself
                    addressStatus = false;
                    return new byte[0];
                }
                if(ctsq == 1)
                {
                    if(pid[0] != 1 || inQueue[0].Count == 0)
                    {
                        return null;
                    }
                    var p = inQueue[0].Dequeue();
                    inFull[0] = false;
                    bempSts |= 1;
                    Update();
                    return p;
                }
                if(ctsq >= 3 && ccpl)
                {
                    EndControl();
                    return new byte[0];
                }
                return null;
            }
            var pipe = PipeFor(endpoint, true);
            if(pipe < 0 || pid[pipe] >= 2 || inQueue[pipe].Count == 0)
            {
                return null;    // NAK (or STALL)
            }
            var packet = inQueue[pipe].Dequeue();
            if(inFull[pipe])
            {
                inFull[pipe] = false;
                brdySts |= (ushort)(1 << pipe);
                Update();
            }
            return packet;
        }

        private void RaiseHost(int endpoint)
        {
            connection?.Raise(endpoint);
        }

        private const int PipeCount = 10;
        private const ushort DVST = 0x1000;
        private const ushort CTRT = 0x0800;

        private const long SYSCFG = 0x00;
        private const long DVSTCTR0 = 0x08;
        private const long CFIFO = 0x14;
        private const long CFIFOSEL = 0x20;
        private const long CFIFOCTR = 0x22;
        private const long D0FIFOSEL = 0x28;
        private const long D0FIFOCTR = 0x2A;
        private const long D1FIFOSEL = 0x2C;
        private const long D1FIFOCTR = 0x2E;
        private const long INTENB0 = 0x30;
        private const long BRDYENB = 0x36;
        private const long NRDYENB = 0x38;
        private const long BEMPENB = 0x3A;
        private const long INTSTS0 = 0x40;
        private const long BRDYSTS = 0x46;
        private const long NRDYSTS = 0x48;
        private const long BEMPSTS = 0x4A;
        private const long USBADDR = 0x50;
        private const long USBREQ = 0x54;
        private const long USBVAL = 0x56;
        private const long USBINDX = 0x58;
        private const long USBLENG = 0x5A;
        private const long DCPMAXP = 0x5E;
        private const long DCPCTR = 0x60;
        private const long PIPESEL = 0x64;
        private const long PIPECFG = 0x68;
        private const long PIPEMAXP = 0x6C;
        private const long PIPEPERI = 0x6E;
        private const long PIPE1CTR = 0x70;
        private const long PIPE1TRE = 0x90;

        private class Connection : IUSBConnection
        {
            public Connection(RenesasRA_USBFS usb)
            {
                this.usb = usb;
            }

            public IUSBPipeSetup ConnectEndpointSetup(byte endpoint)
            {
                if(endpoint != 0 || !usb.Attached)
                {
                    return null;
                }
                if(!usb.hostPresent)
                {
                    usb.Log(LogLevel.Debug, "host connected (bus reset)");
                    usb.HostConnected();
                }
                return Get(0, false);
            }

            public IUSBPipeRead ConnectEndpointRead(byte endpoint) => (endpoint & 0xF) == 0 ? null : Get(endpoint & 0xF, true);

            public IUSBPipeWrite ConnectEndpointWrite(byte endpoint) => (endpoint & 0xF) == 0 ? null : Get(endpoint & 0xF, false);

            public void Dispose()
            {
            }

            public bool HasPipe(int endpoint, bool input) => pipes.ContainsKey((endpoint, input));

            public void Raise(int endpoint)
            {
                foreach(var p in pipes.Where(x => x.Key.Item1 == endpoint).Select(x => x.Value).ToList())
                {
                    p.Raise();
                }
            }

            private Pipe Get(int endpoint, bool input)
            {
                if(!pipes.TryGetValue((endpoint, input), out var p))
                {
                    p = new Pipe(usb, endpoint);
                    pipes[(endpoint, input)] = p;
                }
                return p;
            }

            private readonly RenesasRA_USBFS usb;
            private readonly Dictionary<(int, bool), Pipe> pipes = new Dictionary<(int, bool), Pipe>();
        }

        private class Pipe : IUSBPipeSetup
        {
            public Pipe(RenesasRA_USBFS usb, int endpoint)
            {
                this.usb = usb;
                this.endpoint = endpoint;
            }

            public event Action NewPacket;

            public void Raise() => NewPacket?.Invoke();

            public void SetupPacketWrite(SetupPacket packet)
            {
                usb.Log(LogLevel.Debug, "SETUP {0}", packet);
                usb.HostSetup(Packet.Encode(packet));
            }

            public void Write(byte[] data)
            {
                usb.HostWrites(endpoint, data);
            }

            public bool TryRead(out byte[] data)
            {
                var d = usb.HostReads(endpoint);
                data = d ?? new byte[0];
                return d != null;
            }

            private readonly RenesasRA_USBFS usb;
            private readonly int endpoint;
        }

        private readonly IMachine machine;
        private readonly ushort[] regs = new ushort[0x408 / 2];
        private readonly ushort[] pipeCfg = new ushort[PipeCount];
        private readonly ushort[] pipeMaxp = new ushort[PipeCount];
        private readonly ushort[] pipePeri = new ushort[PipeCount];
        private readonly int[] pid = new int[PipeCount];
        private readonly ushort[] tre = new ushort[PipeCount];
        private readonly ushort[] trn = new ushort[PipeCount];
        private readonly ushort[] trCount = new ushort[PipeCount];
        private readonly List<byte>[] writeBuf = Enumerable.Range(0, PipeCount).Select(_ => new List<byte>()).ToArray();
        private readonly byte[][] readCur = new byte[PipeCount][];
        private readonly int[] readPos = new int[PipeCount];
        private readonly bool[] inFull = new bool[PipeCount];
        private readonly Queue<byte[]>[] inQueue = Enumerable.Range(0, PipeCount).Select(_ => new Queue<byte[]>()).ToArray();
        private readonly Queue<byte[]>[] outQueue = Enumerable.Range(0, PipeCount).Select(_ => new Queue<byte[]>()).ToArray();
        private Connection connection;
        private ushort flags;
        private ushort brdySts, nrdySts, bempSts;
        private int dvsq, ctsq;
        private bool valid, ccpl, hostStatus, addressStatus, hostPresent, resetPending;
        private byte[] heldSetup;
    }
}
