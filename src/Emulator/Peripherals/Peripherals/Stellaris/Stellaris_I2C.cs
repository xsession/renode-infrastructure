//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;
using System.Linq;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.I2C
{
    /// <summary>
    /// I2C of the TI Stellaris LM3S family: the master registers at 0x000 and the slave registers at 0x800.
    /// <list type="bullet">
    /// <item>Master: MSA (address, R/S), MCS (write: RUN, START, STOP, ACK; read: BUSY, ERROR, ADRACK, DATACK, IDLE,
    /// BUSBSY), MDR, MTPR, MIMR / MRIS / MMIS / MICR, MCR (MFE, SFE, LPBK). A command moves one byte to or from the
    /// device registered at the address (<c>@ i2c0 0x50</c>); no device: ADRACK error. A byte takes nine bit times
    /// at the MTPR rate, then the interrupt. MCR.LPBK connects the master to this module's own slave: a byte the
    /// master sends is the slave's RREQ, a byte it reads the slave's TREQ, and the master's step ends when the slave
    /// firmware has read or written SDR.</item>
    /// <item>Slave: SOAR, SCSR (read: RREQ, TREQ, FBR; write: DA), SDR, SIMR / SRIS / SMIS / SICR (data). External
    /// masters for slave firmware: <see cref="MasterWrite"/>, <see cref="MasterRead"/>; the next byte waits until the
    /// firmware has handled the previous one.</item>
    /// </list>
    /// </summary>
    public class Stellaris_I2C : SimpleContainer<II2CPeripheral>, IDoubleWordPeripheral, IKnownSize
    {
        public Stellaris_I2C(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            registers = new DoubleWordRegisterCollection(this);
            registers.DefineRegister(0x000).WithValueField(0, 8, out masterAddress, name: "MSA");
            registers.DefineRegister(0x004).WithValueField(0, 8, valueProviderCallback: _ => MasterStatus, writeCallback: (_, value) => MasterCommand((uint)value), name: "MCS");
            registers.DefineRegister(0x008).WithValueField(0, 8, out masterData, name: "MDR");
            registers.DefineRegister(0x00C, 1).WithValueField(0, 8, out timerPeriod, name: "MTPR");
            registers.DefineRegister(0x010).WithFlag(0, out masterInterruptMask, writeCallback: (_, __) => Update(), name: "MIMR");
            registers.DefineRegister(0x014).WithFlag(0, FieldMode.Read, valueProviderCallback: _ => masterInterrupt, name: "MRIS");
            registers.DefineRegister(0x018).WithFlag(0, FieldMode.Read, valueProviderCallback: _ => masterInterrupt && masterInterruptMask.Value, name: "MMIS");
            registers.DefineRegister(0x01C).WithFlag(0, FieldMode.Write, writeCallback: (_, value) => { if(value) { masterInterrupt = false; Update(); } }, name: "MICR");
            registers.DefineRegister(0x020).WithValueField(0, 8, out masterConfig, name: "MCR");
            registers.DefineRegister(0x800).WithValueField(0, 7, out slaveAddress, name: "SOAR");
            registers.DefineRegister(0x804).WithValueField(0, 8, valueProviderCallback: _ => SlaveStatus, writeCallback: (_, value) => slaveActive = (value & 1) != 0, name: "SCSR");
            registers.DefineRegister(0x808).WithValueField(0, 8, valueProviderCallback: _ => SlaveReadData(), writeCallback: (_, value) => SlaveWriteData((byte)value), name: "SDR");
            registers.DefineRegister(0x80C).WithFlag(0, out slaveInterruptMask, writeCallback: (_, __) => Update(), name: "SIMR");
            registers.DefineRegister(0x810).WithFlag(0, FieldMode.Read, valueProviderCallback: _ => slaveInterrupt, name: "SRIS");
            registers.DefineRegister(0x814).WithFlag(0, FieldMode.Read, valueProviderCallback: _ => slaveInterrupt && slaveInterruptMask.Value, name: "SMIS");
            registers.DefineRegister(0x818).WithFlag(0, FieldMode.Write, writeCallback: (_, value) => { if(value) { slaveInterrupt = false; Update(); } }, name: "SICR");
        }

        public override void Reset()
        {
            registers.Reset();
            busy = false;
            error = 0;
            inTransfer = false;
            current = null;
            writeBuffer.Clear();
            masterInterrupt = false;
            slaveInterrupt = false;
            slaveRequest = 0;
            externalOps.Clear();
            IRQ.Unset();
        }

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public uint ReadDoubleWord(long offset) => registers.Read(offset);

        public void WriteDoubleWord(long offset, uint value) => registers.Write(offset, value);

        /// <summary>An external master writes <paramref name="hexBytes"/> to this module's slave address.</summary>
        public void MasterWrite(string hexBytes)
        {
            foreach(var b in hexBytes.Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries))
            {
                externalOps.Enqueue(Convert.ToInt32(b, 16));
            }
            externalOps.Enqueue(-1);
            Advance();
        }

        /// <summary>An external master reads <paramref name="count"/> bytes from this module's slave.</summary>
        public void MasterRead(int count)
        {
            for(var i = 0; i < count; i++)
            {
                externalOps.Enqueue(-2);
            }
            externalOps.Enqueue(-1);
            masterReceived.Clear();
            Advance();
        }

        public string MasterReceived => string.Join(" ", masterReceived.Select(b => b.ToString("x2")));

        private uint MasterStatus => (busy ? 1u : 0) | error | (inTransfer ? 0 : 0x20u) | (inTransfer ? 0x40u : 0);

        private uint SlaveStatus => slaveRequest;

        private double ByteTime
        {
            get
            {
                // SCL = clock / (20 x (TPR + 1)); the system clock is not known here: assume 50 MHz
                var scl = 50000000.0 / (20 * (timerPeriod.Value + 1));
                return 9 / Math.Max(scl, 1000);
            }
        }

        private void MasterCommand(uint value)
        {
            var run = (value & 1) != 0;
            var start = (value & 2) != 0;
            var stop = (value & 4) != 0;
            var read = (masterAddress.Value & 1) != 0;
            var target = (int)(masterAddress.Value >> 1);
            error = 0;
            // MCR.LPBK: the master is wired to this module's own slave
            if((masterConfig.Value & 1) != 0)
            {
                LoopbackCommand(run, start, stop, read, target);
                return;
            }
            if(start)
            {
                if(inTransfer && current != null && writeBuffer.Count > 0)
                {
                    current.Write(writeBuffer.ToArray());
                    writeBuffer.Clear();
                }
                inTransfer = true;
                current = TryGetByAddress(target, out var device) ? device : null;
                if(current == null)
                {
                    this.Log(LogLevel.Debug, "No device at 0x{0:X}", target);
                    error = 0x2 | 0x4;   // ERROR, ADRACK
                }
            }
            if(run && current != null && inTransfer)
            {
                if(read)
                {
                    var data = current.Read(1);
                    masterData.Value = data.Length > 0 ? data[0] : 0xFFu;
                }
                else
                {
                    writeBuffer.Add((byte)masterData.Value);
                }
            }
            if(stop || (error != 0 && start))
            {
                if(current != null)
                {
                    if(writeBuffer.Count > 0)
                    {
                        current.Write(writeBuffer.ToArray());
                    }
                    current.FinishTransmission();
                }
                writeBuffer.Clear();
                current = null;
                inTransfer = false;
            }
            busy = true;
            machine.ScheduleAction(TimeInterval.FromSeconds(ByteTime), _ =>
            {
                busy = false;
                masterInterrupt = true;
                Update();
            });
        }

        private void LoopbackCommand(bool run, bool start, bool stop, bool read, int target)
        {
            if(start)
            {
                inTransfer = true;
                if(!slaveActive || target != (int)slaveAddress.Value)
                {
                    error = 0x2 | 0x4;   // nobody acknowledges the address
                    inTransfer = !stop;
                    busy = false;
                    masterInterrupt = true;
                    Update();
                    return;
                }
            }
            if(run)
            {
                if(read)
                {
                    slaveRequest = 2;   // TREQ: the slave firmware supplies the byte
                }
                else
                {
                    slaveData = (byte)masterData.Value;
                    slaveRequest = start ? 5u : 1u;   // RREQ, FBR on the first byte after a START
                }
                slaveInterrupt = true;
                loopbackPending = true;
                busy = true;
            }
            if(stop)
            {
                inTransfer = loopbackPending;
                stopAfterLoopback = loopbackPending;
            }
            Update();
        }

        /// <summary>The slave firmware has taken or given the looped-back byte: the master's step is done.</summary>
        private void FinishLoopback(byte value, bool masterRead)
        {
            loopbackPending = false;
            if(masterRead)
            {
                masterData.Value = value;
            }
            busy = false;
            if(stopAfterLoopback)
            {
                inTransfer = false;
                stopAfterLoopback = false;
            }
            masterInterrupt = true;
            Update();
        }

        private void Advance()
        {
            while(slaveRequest == 0 && externalOps.Count > 0)
            {
                var op = externalOps.Dequeue();
                if(op == -1)
                {
                    if(masterReceived.Count > 0)
                    {
                        this.Log(LogLevel.Info, "External master read: {0}", MasterReceived);
                    }
                    continue;
                }
                if(!slaveActive)
                {
                    externalOps.Clear();
                    return;
                }
                if(op == -2)
                {
                    slaveRequest = 2;   // TREQ
                }
                else
                {
                    slaveData = (byte)op;
                    slaveRequest = 1;   // RREQ
                }
                slaveInterrupt = true;
            }
            Update();
        }

        private uint SlaveReadData()
        {
            var value = slaveData;
            if((slaveRequest & 1) != 0)
            {
                if(loopbackPending)
                {
                    slaveRequest = 0;
                    FinishLoopback(0, false);
                    return value;
                }
                Continue();
            }
            return value;
        }

        private void SlaveWriteData(byte value)
        {
            if(slaveRequest == 2)
            {
                if(loopbackPending)
                {
                    slaveRequest = 0;
                    FinishLoopback(value, true);
                    return;
                }
                masterReceived.Add(value);
                Continue();
            }
        }

        private void Continue()
        {
            slaveRequest = 0;
            Update();
            machine.ScheduleAction(TimeInterval.FromMicroseconds(20), _ => Advance());
        }

        private void Update()
        {
            IRQ.Set((masterInterrupt && masterInterruptMask.Value) || (slaveInterrupt && slaveInterruptMask.Value));
        }

        private bool loopbackPending;
        private bool stopAfterLoopback;
        private bool busy;
        private uint error;
        private bool inTransfer;
        private II2CPeripheral current;
        private bool masterInterrupt;
        private bool slaveInterrupt;
        private bool slaveActive;
        private uint slaveRequest;
        private byte slaveData;
        private readonly List<byte> writeBuffer = new List<byte>();
        private readonly List<byte> masterReceived = new List<byte>();
        private readonly Queue<int> externalOps = new Queue<int>();
        private readonly IValueRegisterField masterAddress;
        private readonly IValueRegisterField masterData;
        private readonly IValueRegisterField timerPeriod;
        private readonly IValueRegisterField masterConfig;
        private readonly IValueRegisterField slaveAddress;
        private readonly IFlagRegisterField masterInterruptMask;
        private readonly IFlagRegisterField slaveInterruptMask;
        private readonly DoubleWordRegisterCollection registers;
    }
}
