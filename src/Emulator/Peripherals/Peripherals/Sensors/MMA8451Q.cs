//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Sensor;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// NXP MMA8451Q 3-axis 14-bit accelerometer on I2C (datasheet Rev. 10.3), the register map the drivers use:
    /// STATUS (0x00), OUT_X/Y/Z_MSB/LSB (0x01-0x06, 14-bit left-justified), SYSMOD, INT_SOURCE, WHO_AM_I = 0x1A,
    /// XYZ_DATA_CFG (full scale 2/4/8 g: 4096/2048/1024 counts per g), CTRL_REG1-5 (ACTIVE, F_READ 8-bit fast
    /// read, CTRL_REG2.RST) and the offset registers OFF_X/Y/Z. The outputs follow <see cref="AccelerationX"/>,
    /// Y, Z (in g) while ACTIVE is set; reads auto-increment, wrapping from the last output register to STATUS.
    /// </summary>
    public class MMA8451Q : II2CPeripheral, IProvidesRegisterCollection<ByteRegisterCollection>
    {
        public MMA8451Q()
        {
            RegistersCollection = new ByteRegisterCollection(this);
            DefineRegisters();
        }

        public void Reset()
        {
            RegistersCollection.Reset();
            address = 0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            address = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                RegistersCollection.Write(address, data[i]);
                address = NextAddress(address);
            }
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = RegistersCollection.Read(address);
                address = NextAddress(address);
            }
            return result;
        }

        public void FinishTransmission()
        {
        }

        public decimal AccelerationX { get; set; }

        public decimal AccelerationY { get; set; }

        public decimal AccelerationZ { get; set; } = 1.0m;

        public ByteRegisterCollection RegistersCollection { get; }

        private byte NextAddress(byte current)
        {
            // the output block wraps to STATUS; with F_READ the LSB registers are skipped
            if(fastRead.Value && current >= (byte)Registers.Status && current <= (byte)Registers.OutZMsb)
            {
                return current == (byte)Registers.OutZMsb ? (byte)Registers.Status : (byte)(current == 0 ? 1 : current + 2);
            }
            if(current == (byte)Registers.OutZLsb)
            {
                return (byte)Registers.Status;
            }
            return (byte)(current + 1);
        }

        private short Counts(decimal acceleration, int axisOffset)
        {
            var countsPerG = 4096 >> (int)Math.Min(fullScale.Value, 2);
            var counts = Math.Round(acceleration * countsPerG) + axisOffset * 2;
            return (short)Math.Max(-8192, Math.Min(8191, counts));
        }

        private byte OutputByte(decimal acceleration, IValueRegisterField offset, bool msb)
        {
            if(!active.Value)
            {
                return 0;
            }
            var counts = Counts(acceleration, (sbyte)offset.Value);
            return msb ? (byte)(counts >> 6) : (byte)((counts << 2) & 0xFC);
        }

        private void DefineRegisters()
        {
            Registers.Status.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => active.Value ? 0x0Fu : 0u, name: "STATUS");
            DefineOutput(Registers.OutXMsb, Registers.OutXLsb, () => AccelerationX, () => offsetX);
            DefineOutput(Registers.OutYMsb, Registers.OutYLsb, () => AccelerationY, () => offsetY);
            DefineOutput(Registers.OutZMsb, Registers.OutZLsb, () => AccelerationZ, () => offsetZ);
            Registers.FifoSetup.Define(this)
                .WithValueField(0, 8, name: "F_SETUP");
            Registers.TriggerConfig.Define(this)
                .WithValueField(0, 8, name: "TRIG_CFG");
            Registers.SystemMode.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => active.Value ? 1u : 0u, name: "SYSMOD");
            Registers.InterruptSource.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => active.Value && dataReadyInterrupt.Value ? 1u : 0u, name: "INT_SOURCE");
            Registers.WhoAmI.Define(this, 0x1A)
                .WithValueField(0, 8, FieldMode.Read, name: "WHO_AM_I");
            Registers.DataConfig.Define(this)
                .WithValueField(0, 2, out fullScale, name: "FS")
                .WithReservedBits(2, 2)
                .WithFlag(4, name: "HPF_OUT")
                .WithReservedBits(5, 3);
            Registers.HighPassCutoff.Define(this)
                .WithValueField(0, 8, name: "HP_FILTER_CUTOFF");
            for(var reg = 0x10; reg <= 0x29; reg++)
            {
                // orientation, motion, transient and pulse detection: kept
                RegistersCollection.DefineRegister(reg).WithValueField(0, 8, name: "REG_0x" + reg.ToString("X2"));
            }
            Registers.Control1.Define(this)
                .WithFlag(0, out active, writeCallback: (_, val) => this.Log(LogLevel.Debug, val ? "Active" : "Standby"), name: "ACTIVE")
                .WithFlag(1, out fastRead, name: "F_READ")
                .WithFlag(2, name: "LNOISE")
                .WithValueField(3, 3, name: "DR")
                .WithValueField(6, 2, name: "ASLP_RATE");
            Registers.Control2.Define(this)
                .WithValueField(0, 6, name: "MODS/SLPE/SMODS")
                .WithFlag(6, valueProviderCallback: _ => false, writeCallback: (_, val) =>
                {
                    if(val)
                    {
                        // software reset: every register returns to its reset value
                        RegistersCollection.Reset();
                    }
                }, name: "RST")
                .WithFlag(7, name: "ST");
            Registers.Control3.Define(this)
                .WithValueField(0, 8, name: "CTRL_REG3");
            Registers.Control4.Define(this)
                .WithFlag(0, out dataReadyInterrupt, name: "INT_EN_DRDY")
                .WithValueField(1, 7, name: "INT_EN");
            Registers.Control5.Define(this)
                .WithValueField(0, 8, name: "CTRL_REG5");
            Registers.OffsetX.Define(this)
                .WithValueField(0, 8, out offsetX, name: "OFF_X");
            Registers.OffsetY.Define(this)
                .WithValueField(0, 8, out offsetY, name: "OFF_Y");
            Registers.OffsetZ.Define(this)
                .WithValueField(0, 8, out offsetZ, name: "OFF_Z");
        }

        private void DefineOutput(Registers msb, Registers lsb, Func<decimal> acceleration, Func<IValueRegisterField> offset)
        {
            msb.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => OutputByte(acceleration(), offset(), true), name: msb.ToString());
            lsb.Define(this)
                .WithValueField(0, 8, FieldMode.Read, valueProviderCallback: _ => OutputByte(acceleration(), offset(), false), name: lsb.ToString());
        }

        private byte address;

        private IFlagRegisterField active;
        private IFlagRegisterField fastRead;
        private IFlagRegisterField dataReadyInterrupt;
        private IValueRegisterField fullScale;
        private IValueRegisterField offsetX;
        private IValueRegisterField offsetY;
        private IValueRegisterField offsetZ;

        private enum Registers
        {
            Status = 0x00,
            OutXMsb = 0x01,
            OutXLsb = 0x02,
            OutYMsb = 0x03,
            OutYLsb = 0x04,
            OutZMsb = 0x05,
            OutZLsb = 0x06,
            FifoSetup = 0x09,
            TriggerConfig = 0x0A,
            SystemMode = 0x0B,
            InterruptSource = 0x0C,
            WhoAmI = 0x0D,
            DataConfig = 0x0E,
            HighPassCutoff = 0x0F,
            Control1 = 0x2A,
            Control2 = 0x2B,
            Control3 = 0x2C,
            Control4 = 0x2D,
            Control5 = 0x2E,
            OffsetX = 0x2F,
            OffsetY = 0x30,
            OffsetZ = 0x31,
        }
    }
}
