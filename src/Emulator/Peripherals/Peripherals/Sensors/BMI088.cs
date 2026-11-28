//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Common part of the two BMI088 dies: a byte register file reached over SPI (address byte, bit 7 = read,
    /// auto-increment) or I2C, a sample clock at the output data rate and data-ready pulses on the interrupt pins.
    /// </summary>
    public abstract class BMI088_Die : ISPIPeripheral, II2CPeripheral
    {
        protected BMI088_Die(IMachine machine, bool spiDummyByte)
        {
            this.machine = machine;
            this.spiDummyByte = spiDummyByte;
            sampleTimer = new LimitTimer(machine.ClockSource, 100, this, "sample", limit: 1, enabled: false, eventEnabled: true, autoUpdate: true);
            sampleTimer.LimitReached += OnSample;
        }

        public virtual void Reset()
        {
            Array.Clear(registers, 0, registers.Length);
            phase = Phase.Address;
            sampleTimer.Enabled = false;
            ResetRegisters();
            UpdateSampling();
        }

        // SPI: the first byte of a transfer is the address (bit 7 set = read)
        public byte Transmit(byte data)
        {
            switch(phase)
            {
            case Phase.Address:
                address = data & 0x7F;
                reading = (data & 0x80) != 0;
                phase = reading && spiDummyByte ? Phase.Dummy : Phase.Data;
                return 0xFF;
            case Phase.Dummy:
                phase = Phase.Data;
                return 0xFF;
            default:
                if(reading)
                {
                    return ReadRegister(address++);
                }
                WriteRegister(address++, data);
                return 0xFF;
            }
        }

        public void FinishTransmission()
        {
            phase = Phase.Address;
        }

        // I2C: data[0] is the register address, the rest is written from there
        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            address = data[0] & 0x7F;
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(address++, data[i]);
            }
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = ReadRegister(address++);
            }
            return result;
        }

        /// <summary>Microseconds a data-ready pulse stays active.</summary>
        public ulong DataReadyPulseMicroseconds { get; set; } = 50;

        protected abstract void ResetRegisters();

        protected abstract byte ReadRegister(int register);

        protected abstract void WriteRegister(int register, byte value);

        protected abstract void LatchSample();

        protected abstract bool SamplingEnabled { get; }

        protected abstract double OutputDataRate { get; }

        protected void UpdateSampling()
        {
            var enabled = SamplingEnabled;
            if(enabled)
            {
                var frequency = (ulong)Math.Max(1, Math.Round(OutputDataRate));
                if(sampleTimer.Frequency != frequency)
                {
                    sampleTimer.Frequency = frequency;
                }
            }
            if(sampleTimer.Enabled != enabled)
            {
                sampleTimer.Enabled = enabled;
                if(enabled)
                {
                    sampleTimer.Value = 0;
                }
            }
        }

        protected void Pulse(GPIO pin, bool enabled, bool activeHigh)
        {
            if(!enabled)
            {
                return;
            }
            pin.Set(activeHigh);
            machine.ScheduleAction(TimeInterval.FromMicroseconds(DataReadyPulseMicroseconds), _ => pin.Set(!activeHigh));
        }

        protected static short Clamp16(double value)
        {
            return (short)Math.Max(short.MinValue, Math.Min(short.MaxValue, Math.Round(value)));
        }

        protected void Put16(int register, short value)
        {
            registers[register] = (byte)(value & 0xFF);
            registers[register + 1] = (byte)((value >> 8) & 0xFF);
        }

        protected readonly byte[] registers = new byte[0x80];
        protected readonly IMachine machine;

        private void OnSample()
        {
            LatchSample();
        }

        private readonly bool spiDummyByte;
        private readonly LimitTimer sampleTimer;
        private Phase phase;
        private int address;
        private bool reading;

        private enum Phase
        {
            Address,
            Dummy,
            Data,
        }
    }

    /// <summary>
    /// BMI088 accelerometer die (Bosch BST-BMI088-DS001): chip ID 0x1E, ranges ±3/6/12/24 g, ODR 12.5-1600 Hz,
    /// temperature, sensor time, data-ready on INT1/INT2 (INT_MAP_DATA, INTx_IO_CTRL). SPI reads return one dummy
    /// byte before the data. Inputs: <see cref="AccelerationX"/>-Z in g, <see cref="Temperature"/> in °C.
    /// The FIFO and self-test are not modelled.
    /// </summary>
    public class BMI088_Accelerometer : BMI088_Die
    {
        public BMI088_Accelerometer(IMachine machine) : base(machine, spiDummyByte: true)
        {
            Reset();
        }

        public decimal AccelerationX { get; set; }

        public decimal AccelerationY { get; set; }

        public decimal AccelerationZ { get; set; } = 1.0m;

        public decimal Temperature { get; set; } = 25.0m;

        public GPIO Int1 { get; } = new GPIO();

        public GPIO Int2 { get; } = new GPIO();

        protected override void ResetRegisters()
        {
            registers[ChipId] = 0x1E;
            registers[AccConf] = 0xA8;
            registers[AccRange] = 0x01;
            registers[Int1IoCtrl] = 0x00;
            registers[Int2IoCtrl] = 0x00;
            registers[AccPwrConf] = 0x03;
            registers[AccPwrCtrl] = 0x00;
            Int1.Unset();
            Int2.Unset();
        }

        protected override byte ReadRegister(int register)
        {
            register &= 0x7F;
            switch(register)
            {
            case SensorTime0:
            case SensorTime1:
            case SensorTime2:
                // 24-bit counter at 25.6 kHz (39.0625 us per LSB)
                var ticks = (ulong)(machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds * 25600.0);
                return (byte)(ticks >> (8 * (register - SensorTime0)));
            case AccIntStat1:
                var status = registers[AccIntStat1];
                registers[AccIntStat1] = 0;
                return status;
            case AccStatus:
                var drdy = registers[AccStatus];
                return drdy;
            case AccDataX:
                // reading the data clears the data-ready status
                registers[AccStatus] &= 0x7F;
                return registers[register];
            default:
                return registers[register];
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            register &= 0x7F;
            switch(register)
            {
            case AccSoftReset:
                if(value == 0xB6)
                {
                    Reset();
                }
                return;
            case AccConf:
            case AccRange:
            case Int1IoCtrl:
            case Int2IoCtrl:
            case IntMapData:
            case AccPwrConf:
            case AccPwrCtrl:
            case AccSelfTest:
                registers[register] = value;
                UpdateSampling();
                if(register == Int1IoCtrl || register == Int2IoCtrl)
                {
                    IdleLevels();
                }
                return;
            default:
                this.Log(LogLevel.Debug, "Write 0x{0:X2} to read-only or unmodelled register 0x{1:X2}", value, register);
                return;
            }
        }

        protected override bool SamplingEnabled => (registers[AccPwrCtrl] & 0x04) != 0;

        protected override double OutputDataRate
        {
            get
            {
                var odr = registers[AccConf] & 0x0F;
                return odr < 5 ? 12.5 : 12.5 * Math.Pow(2, odr - 5);
            }
        }

        protected override void LatchSample()
        {
            // LSB per g = 32768 / (1.5 * 2^(range + 1))
            var lsbPerG = 32768.0 / (1.5 * Math.Pow(2, (registers[AccRange] & 0x03) + 1));
            Put16(AccDataX, Clamp16((double)AccelerationX * lsbPerG));
            Put16(AccDataX + 2, Clamp16((double)AccelerationY * lsbPerG));
            Put16(AccDataX + 4, Clamp16((double)AccelerationZ * lsbPerG));
            // temperature: 11 bit, 0.125 K/LSB, 0 = 23 °C; TEMP_MSB = bits 10..3, TEMP_LSB bits 7..5 = bits 2..0
            var temperature = (int)Math.Round(((double)Temperature - 23.0) / 0.125);
            temperature = Math.Max(-1024, Math.Min(1023, temperature)) & 0x7FF;
            registers[TempMsb] = (byte)(temperature >> 3);
            registers[TempLsb] = (byte)((temperature & 0x7) << 5);
            registers[AccStatus] |= 0x80;
            registers[AccIntStat1] |= 0x80;
            var map = registers[IntMapData];
            Pulse(Int1, (map & 0x04) != 0 && (registers[Int1IoCtrl] & 0x08) != 0, (registers[Int1IoCtrl] & 0x02) != 0);
            Pulse(Int2, (map & 0x40) != 0 && (registers[Int2IoCtrl] & 0x08) != 0, (registers[Int2IoCtrl] & 0x02) != 0);
        }

        private void IdleLevels()
        {
            // an enabled output idles at its inactive level
            if((registers[Int1IoCtrl] & 0x08) != 0)
            {
                Int1.Set((registers[Int1IoCtrl] & 0x02) == 0);
            }
            if((registers[Int2IoCtrl] & 0x08) != 0)
            {
                Int2.Set((registers[Int2IoCtrl] & 0x02) == 0);
            }
        }

        private const int ChipId = 0x00;
        private const int AccStatus = 0x03;
        private const int AccDataX = 0x12;
        private const int SensorTime0 = 0x18;
        private const int SensorTime1 = 0x19;
        private const int SensorTime2 = 0x1A;
        private const int AccIntStat1 = 0x1D;
        private const int TempMsb = 0x22;
        private const int TempLsb = 0x23;
        private const int AccConf = 0x40;
        private const int AccRange = 0x41;
        private const int Int1IoCtrl = 0x53;
        private const int Int2IoCtrl = 0x54;
        private const int IntMapData = 0x58;
        private const int AccSelfTest = 0x6D;
        private const int AccPwrConf = 0x7C;
        private const int AccPwrCtrl = 0x7D;
        private const int AccSoftReset = 0x7E;
    }

    /// <summary>
    /// BMI088 gyroscope die (Bosch BST-BMI088-DS001): chip ID 0x0F, ranges ±125-2000 °/s, ODR 100-2000 Hz, normal
    /// and (deep) suspend, data-ready on INT3/INT4 (GYRO_INT_CTRL, INT3_INT4_IO_CONF/MAP). SPI reads have no dummy
    /// byte. Inputs: <see cref="AngularRateX"/>-Z in °/s. The FIFO and self-test are not modelled (the built-in
    /// self test reports "ready, passed").
    /// </summary>
    public class BMI088_Gyroscope : BMI088_Die
    {
        public BMI088_Gyroscope(IMachine machine) : base(machine, spiDummyByte: false)
        {
            Reset();
        }

        public decimal AngularRateX { get; set; }

        public decimal AngularRateY { get; set; }

        public decimal AngularRateZ { get; set; }

        public GPIO Int3 { get; } = new GPIO();

        public GPIO Int4 { get; } = new GPIO();

        protected override void ResetRegisters()
        {
            registers[ChipId] = 0x0F;
            registers[GyroRange] = 0x00;
            registers[GyroBandwidth] = 0x80;
            registers[GyroLpm1] = 0x00;
            registers[Int3Int4IoConf] = 0x0F;
            registers[GyroSelfTest] = 0x12;
            Int3.Unset();
            Int4.Unset();
        }

        protected override byte ReadRegister(int register)
        {
            register &= 0x7F;
            if(register == GyroIntStat1)
            {
                var status = registers[GyroIntStat1];
                registers[GyroIntStat1] = 0;
                return status;
            }
            return registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            register &= 0x7F;
            switch(register)
            {
            case GyroSoftReset:
                if(value == 0xB6)
                {
                    Reset();
                }
                return;
            case GyroBandwidth:
                registers[register] = (byte)(0x80 | (value & 0x0F));
                UpdateSampling();
                return;
            case GyroRange:
            case GyroLpm1:
            case GyroIntCtrl:
            case Int3Int4IoConf:
            case Int3Int4IoMap:
                registers[register] = value;
                UpdateSampling();
                if(register == Int3Int4IoConf || register == Int3Int4IoMap)
                {
                    IdleLevels();
                }
                return;
            case GyroSelfTest:
                // trig_bist: the test finishes at once and passes
                registers[GyroSelfTest] = 0x12;
                return;
            default:
                this.Log(LogLevel.Debug, "Write 0x{0:X2} to read-only or unmodelled register 0x{1:X2}", value, register);
                return;
            }
        }

        protected override bool SamplingEnabled => (registers[GyroLpm1] & 0xA0) == 0;

        protected override double OutputDataRate
        {
            get
            {
                switch(registers[GyroBandwidth] & 0x0F)
                {
                case 0x00:
                case 0x01:
                    return 2000;
                case 0x02:
                    return 1000;
                case 0x03:
                    return 400;
                case 0x04:
                case 0x06:
                    return 200;
                default:
                    return 100;
                }
            }
        }

        protected override void LatchSample()
        {
            // LSB per °/s: 16.384 at ±2000 °/s, doubling with each smaller range
            var lsbPerDps = 16.384 * Math.Pow(2, Math.Min(4, registers[GyroRange] & 0x07));
            Put16(RateX, Clamp16((double)AngularRateX * lsbPerDps));
            Put16(RateX + 2, Clamp16((double)AngularRateY * lsbPerDps));
            Put16(RateX + 4, Clamp16((double)AngularRateZ * lsbPerDps));
            registers[GyroIntStat1] |= 0x80;
            if((registers[GyroIntCtrl] & 0x80) == 0)
            {
                return;
            }
            var conf = registers[Int3Int4IoConf];
            var map = registers[Int3Int4IoMap];
            Pulse(Int3, (map & 0x01) != 0, (conf & 0x01) != 0);
            Pulse(Int4, (map & 0x80) != 0, (conf & 0x04) != 0);
        }

        private void IdleLevels()
        {
            var conf = registers[Int3Int4IoConf];
            var map = registers[Int3Int4IoMap];
            if((map & 0x01) != 0)
            {
                Int3.Set((conf & 0x01) == 0);
            }
            if((map & 0x80) != 0)
            {
                Int4.Set((conf & 0x04) == 0);
            }
        }

        private const int ChipId = 0x00;
        private const int RateX = 0x02;
        private const int GyroIntStat1 = 0x0A;
        private const int GyroRange = 0x0F;
        private const int GyroBandwidth = 0x10;
        private const int GyroLpm1 = 0x11;
        private const int GyroSoftReset = 0x14;
        private const int GyroIntCtrl = 0x15;
        private const int Int3Int4IoConf = 0x16;
        private const int Int3Int4IoMap = 0x18;
        private const int GyroSelfTest = 0x3C;
    }
}
