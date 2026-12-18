//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Analog Devices ADXL362 accelerometer, SPI only (mode 0). Facts from Zephyr adxl362.h/.c, ADI no-OS adxl362, the
    /// annem/ADXL362 library and the data sheet's register titles:
    /// <list type="bullet">
    /// <item>A transfer is a command, an address, then data: 0x0A writes, 0x0B reads (the address advances), 0x0D reads the
    /// FIFO without an address.</item>
    /// <item>DEVID_AD 00 = 0xAD, DEVID_MST 01 = 0x1D, PARTID 02 = 0xF2. XDATA/YDATA/ZDATA 08-0A: the 8 most significant bits.
    /// STATUS 0B (DATA_RDY 0). XDATA_L..ZDATA_H 0E-13 and TEMP_L/H 14-15: 12 bits, sign-extended, low byte first.
    /// SOFT_RESET 1F: 0x52 resets. INTMAP1/2 2A/2B: bit 0 DATA_RDY, bit 7 INT_LOW. FILTER_CTL 2C: RANGE 7..6 (±2/4/8 g,
    /// 1/2/4 mg per LSB), ODR 2..0 (12.5-400 Hz). POWER_CTL 2D: MEASURE 1..0 (0 standby, 2 measure).</item>
    /// <item>Temperature: (raw - 350) × 0.065 + 25 °C (Zephyr).</item>
    /// </list>
    /// Not found in the sources opened (the data sheet did not load): REVID 03 (reads 0 here), the reset value of FILTER_CTL
    /// (0x13 here: ±2 g as ADI's driver assumes, 100 Hz), how DATA_RDY clears (here by reading any of 08-15), and the time to
    /// the first value (one period). INT1/INT2 (<see cref="SensorChip.Interrupt"/>, <see cref="Interrupt2"/>) carry DATA_RDY
    /// only; activity/inactivity, FIFO (reads 0), self-test and the wake-up and autosleep modes are only storage.
    /// </summary>
    [Chip("ADXL362", 0)]
    public class ADXL362 : SensorChip
    {
        public ADXL362(IMachine machine) : base(machine)
        {
            Interrupt2 = new GPIO();
            Reset();
        }

        public GPIO Interrupt2 { get; }

        [Measures("g", -8, 8)] public double AccelerationX { get; set; }
        [Measures("g", -8, 8)] public double AccelerationY { get; set; }
        [Measures("g", -8, 8)] public double AccelerationZ { get; set; } = 1;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        public override void Reset()
        {
            System.Array.Clear(registers, 0, registers.Length);
            bytes = 0;
            base.Reset();
        }

        public override void Write(byte[] data)
        {
            this.Log(LogLevel.Warning, "The ADXL362 has no I2C port");
        }

        public override byte[] Read(int count = 1) => new byte[count];

        public override void FinishTransmission()
        {
            bytes = 0;
        }

        public override byte Transmit(byte data)
        {
            Update();
            switch(bytes++)
            {
            case 0:
                command = data;
                return 0;
            case 1:
                if(command == 0x0D)
                {
                    return 0;
                }
                pointer = data & 0x3F;
                return 0;
            }
            if(command == 0x0B)
            {
                return ReadRegister(pointer++ & 0x3F);
            }
            if(command == 0x0A)
            {
                WriteRegister(pointer++ & 0x3F, data);
            }
            return 0;
        }

        protected override bool InterruptUsed => ((registers[0x2A] | registers[0x2B]) & 1) != 0;

        protected override void PowerOn()
        {
            registers[0x00] = 0xAD;
            registers[0x01] = 0x1D;
            registers[0x02] = 0xF2;
            registers[FilterCtl] = 0x13;
            ShowPins();
        }

        protected override void Sample()
        {
            var perG = 1000.0 / (1 << (registers[FilterCtl] >> 6 & 3));
            var axes = new[] { AccelerationX, AccelerationY, AccelerationZ };
            for(var i = 0; i < 3; i++)
            {
                var raw = (short)(Signed(axes[i] * perG, 12) << 4) >> 4;
                registers[0x0E + 2 * i] = (byte)raw;
                registers[0x0F + 2 * i] = (byte)(raw >> 8);
                registers[0x08 + i] = (byte)(raw >> 4);
            }
            var t = (short)(Signed((Temperature - 25) / 0.065 + 350, 12) << 4) >> 4;
            registers[0x14] = (byte)t;
            registers[0x15] = (byte)(t >> 8);
            registers[Status] |= 0x01;
            ShowPins();
        }

        private byte ReadRegister(int register)
        {
            var value = registers[register];
            if(register >= 0x08 && register <= 0x15 && register != Status)
            {
                registers[Status] &= 0xFE;
                ShowPins();
            }
            return value;
        }

        private void WriteRegister(int register, byte value)
        {
            if(register == 0x1F)
            {
                if(value == 0x52)
                {
                    Reset();
                }
                return;
            }
            if(register < 0x20 || register > 0x2E)
            {
                return;
            }
            registers[register] = value;
            if(register == FilterCtl || register == PowerCtl)
            {
                if((registers[PowerCtl] & 3) == 2)
                {
                    Continuous(1 / (12.5 * (1 << System.Math.Min(5, registers[FilterCtl] & 7))));
                }
                else
                {
                    StopSampling();
                }
            }
            ShowPins();
        }

        private void ShowPins()
        {
            var ready = (registers[Status] & 1) != 0;
            Interrupt.Set((ready && (registers[0x2A] & 1) != 0) != ((registers[0x2A] & 0x80) != 0));
            Interrupt2.Set((ready && (registers[0x2B] & 1) != 0) != ((registers[0x2B] & 0x80) != 0));
        }

        private readonly byte[] registers = new byte[64];
        private int bytes, command, pointer;

        private const int Status = 0x0B;
        private const int FilterCtl = 0x2C;
        private const int PowerCtl = 0x2D;
    }
}
