//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC30F SPI: SPIxSTAT, SPIxCON, SPIxBUF (SPI1 at 0x0220, SPI2 at 0x0226). Master mode
    /// exchanges each written byte (MODE16: two bytes, high first) with the attached
    /// ISPIPeripheral at once; SPIRBF, SPIROV and the interrupt follow. Slave chip selects
    /// are GPIOs driven by the firmware. Disabling the module ends the transmission.
    /// </summary>
    public class dsPIC30_SPI : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public dsPIC30_SPI(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }
        public long Size => 6;

        public override void Reset()
        {
            stat = con = 0;
            rx = 0;
            rbf = false;
        }

        public ushort ReadWord(long offset) => Read(offset & ~1L);
        public void WriteWord(long offset, ushort value) => Write(offset & ~1L, value, 0xFFFF);
        public byte ReadByte(long offset) => (byte)(Read(offset & ~1L) >> (int)(8 * (offset & 1)));
        public void WriteByte(long offset, byte value)
        {
            var shift = (int)(8 * (offset & 1));
            Write(offset & ~1L, (ushort)(value << shift), (ushort)(0xFF << shift));
        }

        private ushort Read(long offset)
        {
            switch(offset)
            {
            case 0: return (ushort)(stat | (rbf ? 1 : 0));
            case 2: return con;
            case 4: rbf = false; return rx;
            default: return 0;
            }
        }

        private void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0:
            {
                var was = stat;
                stat = (ushort)(((stat & ~mask) | (value & mask)) & 0xA040);
                if((was & 0x8000) != 0 && (stat & 0x8000) == 0)
                {
                    RegisteredPeripheral?.FinishTransmission();
                }
                break;
            }
            case 2: con = (ushort)(((con & ~mask) | (value & mask)) & 0x6FFF); break;
            case 4:
                if((stat & 0x8000) == 0)
                {
                    break;
                }
                if((con & 0x20) == 0)
                {
                    this.Log(LogLevel.Warning, "SPI slave mode is not modelled");
                    break;
                }
                var data = (ushort)(value & mask);
                var device = RegisteredPeripheral;
                ushort received;
                if((con & 0x400) != 0)
                {
                    var hi = device?.Transmit((byte)(data >> 8)) ?? 0xFF;
                    var lo = device?.Transmit((byte)data) ?? 0xFF;
                    received = (ushort)(hi << 8 | lo);
                }
                else
                {
                    received = device?.Transmit((byte)data) ?? 0xFF;
                }
                if(rbf)
                {
                    stat |= 0x40;     // SPIROV
                }
                else
                {
                    rx = received;
                    rbf = true;
                }
                IRQ.Blink();
                break;
            }
        }

        private ushort stat, con, rx;
        private bool rbf;
    }

    /// <summary>
    /// dsPIC30F I2C master at 0x0200: I2CRCV, I2CTRN, I2CBRG, I2CCON, I2CSTAT, I2CADD.
    /// Devices register at their 7-bit address. Start/repeated start/stop/receive/acknowledge
    /// complete at once and raise MasterIRQ; a missing device NACKs. Written bytes reach the
    /// device on the next repeated start or stop. Slave mode is not modelled.
    /// </summary>
    public class dsPIC30_I2C : SimpleContainer<II2CPeripheral>, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        public dsPIC30_I2C(IMachine machine) : base(machine)
        {
            MasterIRQ = new GPIO();
            SlaveIRQ = new GPIO();
            Reset();
        }

        public GPIO MasterIRQ { get; }
        public GPIO SlaveIRQ { get; }
        public long Size => 0x0C;

        public override void Reset()
        {
            rcv = trn = brg = 0;
            con = 0x1000;
            stat = 0;
            add = 0;
            device = null;
            state = State.Idle;
            pending.Clear();
        }

        public ushort ReadWord(long offset) => Read(offset & ~1L);
        public void WriteWord(long offset, ushort value) => Write(offset & ~1L, value, 0xFFFF);
        public byte ReadByte(long offset) => (byte)(Read(offset & ~1L) >> (int)(8 * (offset & 1)));
        public void WriteByte(long offset, byte value)
        {
            var shift = (int)(8 * (offset & 1));
            Write(offset & ~1L, (ushort)(value << shift), (ushort)(0xFF << shift));
        }

        private ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x0: stat &= unchecked((ushort)~0x0002); return rcv;
            case 0x2: return trn;
            case 0x4: return brg;
            case 0x6: return con;
            case 0x8: return stat;
            case 0xA: return add;
            default: return 0;
            }
        }

        private void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x2:
                trn = (ushort)((value & mask) & 0xFF);
                Transmit((byte)trn);
                break;
            case 0x4: brg = (ushort)(((brg & ~mask) | (value & mask)) & 0x1FF); break;
            case 0x6:
                con = (ushort)((con & ~mask) | (value & mask));
                Control();
                break;
            case 0x8:
                // software can clear IWCOL, I2COV, BCL
                stat &= (ushort)~(~value & mask & 0x04C0);
                break;
            case 0xA: add = (ushort)(((add & ~mask) | (value & mask)) & 0x3FF); break;
            }
        }

        private void Control()
        {
            if((con & 0x8000) == 0)
            {
                return;
            }
            if((con & 0x0001) != 0)          // SEN
            {
                con &= unchecked((ushort)~0x0001);
                Flush();
                state = State.Address;
                stat = (ushort)((stat | 0x0008) & ~0x0010);
                MasterIRQ.Blink();
            }
            if((con & 0x0002) != 0)          // RSEN
            {
                con &= unchecked((ushort)~0x0002);
                Flush();
                state = State.Address;
                stat |= 0x0008;
                MasterIRQ.Blink();
            }
            if((con & 0x0004) != 0)          // PEN
            {
                con &= unchecked((ushort)~0x0004);
                Flush();
                device?.FinishTransmission();
                device = null;
                state = State.Idle;
                stat = (ushort)((stat | 0x0010) & ~0x0008);
                MasterIRQ.Blink();
            }
            if((con & 0x0008) != 0)          // RCEN
            {
                con &= unchecked((ushort)~0x0008);
                if(state == State.Reading && device != null)
                {
                    var data = device.Read(1);
                    rcv = data.Length > 0 ? data[0] : (ushort)0xFF;
                }
                else
                {
                    rcv = 0xFF;
                }
                if((stat & 0x0002) != 0)
                {
                    stat |= 0x0040;          // I2COV
                }
                stat |= 0x0002;              // RBF
                MasterIRQ.Blink();
            }
            if((con & 0x0010) != 0)          // ACKEN
            {
                con &= unchecked((ushort)~0x0010);
                MasterIRQ.Blink();
            }
        }

        private void Transmit(byte data)
        {
            switch(state)
            {
            case State.Address:
                var address = data >> 1;
                device = TryGetByAddress(address, out var d) ? d : null;
                state = device == null ? State.Idle : ((data & 1) != 0 ? State.Reading : State.Writing);
                SetAck(device != null);
                if(device == null)
                {
                    this.Log(LogLevel.Debug, "No I2C device at 0x{0:X2}", address);
                }
                break;
            case State.Writing:
                pending.Add(data);
                SetAck(true);
                break;
            default:
                SetAck(false);
                break;
            }
            stat &= unchecked((ushort)~0x4001);  // TBF, TRSTAT clear: done
            MasterIRQ.Blink();
        }

        private void SetAck(bool ack)
        {
            if(ack)
            {
                stat &= unchecked((ushort)~0x8000);
            }
            else
            {
                stat |= 0x8000;
            }
        }

        private void Flush()
        {
            if(pending.Count > 0 && device != null)
            {
                device.Write(pending.ToArray());
            }
            pending.Clear();
        }

        private ushort rcv, trn, brg, con, stat, add;
        private II2CPeripheral device;
        private State state;
        private readonly List<byte> pending = new List<byte>();

        private enum State { Idle, Address, Writing, Reading }
    }
}
