//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// InvenSense (TDK) MPU-6500, ICM-20602 and ICM-20689 accelerometer and gyroscope, I2C 0x68 (AD0 low) or 0x69, or SPI (bit 7
    /// of the first byte reads, no dummy byte, the address advances). The three share the MPU-6500's register map (Linux
    /// inv_mpu6050, PX4 invensense drivers, MPU-6500 product specification):
    /// <list type="bullet">
    /// <item>WHO_AM_I 75: 0x70 MPU-6500, 0x12 ICM-20602, 0x98 ICM-20689. PWR_MGMT_1 6B: DEVICE_RESET 7, SLEEP 6, CLKSEL 2..0;
    /// after a reset it reads 0x01 (MPU-6500), 0x41 (ICM-20602, whose CONFIG then reads 0x80) or 0x40 (ICM-20689), the
    /// values PX4 waits for. PWR_MGMT_2 6C turns axes off.</item>
    /// <item>SMPLRT_DIV 19, CONFIG 1A (DLPF_CFG 2..0), GYRO_CONFIG 1B (FS_SEL 4..3: ±250-2000 °/s, 131/65.5/32.8/16.4 LSB per °/s;
    /// FCHOICE_B 1..0), ACCEL_CONFIG 1C (AFS_SEL 4..3: ±2-16 g, 16384 LSB/g at ±2 g), ACCEL_CONFIG2 1D.</item>
    /// <item>Data 3B-48, high byte first: acceleration, temperature (MPU-6500: 333.87 LSB/°C, 0 at 21 °C; ICM-20602/20689:
    /// 326.8 LSB/°C, 0 at 25 °C), angular rate.</item>
    /// <item>INT_PIN_CFG 37 (ACTL 7 active low, LATCH_INT_EN 5, INT_ANYRD_2CLEAR 4), INT_ENABLE 38 (RAW_RDY_EN 0),
    /// INT_STATUS 3A (RAW_DATA_RDY 0, cleared by reading it, or by any read with INT_ANYRD_2CLEAR). INT
    /// (<see cref="SensorChip.Interrupt"/>) is a 50 µs pulse without the latch, shown here as a pulse of no length.</item>
    /// </list>
    /// The sample rate is 1 kHz / (1 + SMPLRT_DIV) with DLPF_CFG 1..6, else 8 kHz / (1 + SMPLRT_DIV) (the 32 kHz of FCHOICE_B is
    /// taken as 8 kHz). Start-up times (35 ms gyroscope) are not modelled. FIFO, filters, offsets, self-test, wake-on-motion,
    /// the auxiliary I2C master, FSYNC and the low-power accelerometer mode are only storage; USER_CTRL's resets are done at once.
    /// </summary>
    [Chip("MPU6500", 0x68)]
    [Chip("ICM20602", 0x68, "variant=ICM20602")]
    [Chip("ICM20689", 0x68, "variant=ICM20689")]
    public class MPU6500 : RegisterChip
    {
        public MPU6500(IMachine machine, string variant = "MPU6500") : base(machine)
        {
            switch(variant)
            {
            case "MPU6500":
                identity = 0x70;
                powerAfterReset = 0x01;
                temperatureZero = 21;
                perDegreeC = 333.87;
                break;
            case "ICM20602":
                identity = 0x12;
                powerAfterReset = 0x41;
                configAfterReset = 0x80;
                temperatureZero = 25;
                perDegreeC = 326.8;
                break;
            case "ICM20689":
                identity = 0x98;
                powerAfterReset = 0x40;
                temperatureZero = 25;
                perDegreeC = 326.8;
                break;
            default:
                throw new Exceptions.ConstructionException($"{variant} is not one of MPU6500, ICM20602, ICM20689");
            }
            Reset();
        }

        [Measures("g", -16, 16)] public double AccelerationX { get; set; }
        [Measures("g", -16, 16)] public double AccelerationY { get; set; }
        [Measures("g", -16, 16)] public double AccelerationZ { get; set; } = 1;
        [Measures("deg/s", -2000, 2000)] public double AngularRateX { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateY { get; set; }
        [Measures("deg/s", -2000, 2000)] public double AngularRateZ { get; set; }
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => Bit(IntEnable, 0) && Interrupt.IsConnected;

        protected override void PowerOn()
        {
            Registers[WhoAmI] = identity;
            Registers[Power1] = powerAfterReset;
            Registers[Config] = configAfterReset;
            ShowPin(false);
            SetRate();
        }

        protected override int Address(byte first) => first & 0x7F;

        protected override int Next(int register) => register + 1 & 0x7F;

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == IntStatus || Bit(IntPinConfig, 4))
            {
                if(Bit(IntStatus, 0))
                {
                    Registers[IntStatus] = 0;
                    ShowPin(false);
                }
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register == WhoAmI || register == IntStatus || register >= 0x3B && register <= 0x60)
            {
                return;
            }
            if(register == Power1 && (value & 0x80) != 0)
            {
                StopSampling();
                Reset();
                return;
            }
            Registers[register] = value;
            switch(register)
            {
            case 0x68:
            case 0x6A:
                Registers[register] &= (byte)(register == 0x68 ? 0x00 : 0xF0 & ~0x08 & ~0x04);   // resets are done at once
                break;
            case IntPinConfig:
                ShowPin(Bit(IntStatus, 0) && Bit(IntEnable, 0) && Bit(IntPinConfig, 5));
                break;
            case Power1:
            case 0x6C:
            case 0x19:
            case Config:
            case GyroConfig:
            case IntEnable:
                SetRate();
                break;
            }
        }

        protected override void Sample()
        {
            var power2 = Registers[0x6C];
            var accelerations = new[] { AccelerationX, AccelerationY, AccelerationZ };
            var rates = new[] { AngularRateX, AngularRateY, AngularRateZ };
            var perG = 16384.0 / (1 << Bits(AccelConfig, 3, 2));
            var perDegree = new[] { 131.0, 65.5, 32.8, 16.4 }[Bits(GyroConfig, 3, 2)];
            for(var i = 0; i < 3; i++)
            {
                if((power2 >> 5 - i & 1) == 0)
                {
                    Big(0x3B + 2 * i, Signed(accelerations[i] * perG, 16));
                }
                if((power2 >> 2 - i & 1) == 0)
                {
                    Big(0x43 + 2 * i, Signed(rates[i] * perDegree, 16));
                }
            }
            Big(0x41, Signed((Temperature - temperatureZero) * perDegreeC, 16));
            Registers[IntStatus] |= 0x01;
            if(Bit(IntEnable, 0))
            {
                ShowPin(true);
                if(!Bit(IntPinConfig, 5))
                {
                    ShowPin(false);
                }
            }
        }

        private void SetRate()
        {
            if(Bit(Power1, 6) || (Registers[0x6C] & 0x3F) == 0x3F)
            {
                StopSampling();
                return;
            }
            var filtered = Bits(Config, 0, 3) != 0 && Bits(Config, 0, 3) != 7 && Bits(GyroConfig, 0, 2) == 0;
            Continuous((1 + Registers[0x19]) / (filtered ? 1000.0 : 8000.0));
        }

        private void ShowPin(bool active)
        {
            Interrupt.Set(active != Bit(IntPinConfig, 7));
        }

        private readonly byte identity, powerAfterReset, configAfterReset;
        private readonly double temperatureZero, perDegreeC;

        private const int Config = 0x1A;
        private const int GyroConfig = 0x1B;
        private const int AccelConfig = 0x1C;
        private const int IntPinConfig = 0x37;
        private const int IntEnable = 0x38;
        private const int IntStatus = 0x3A;
        private const int Power1 = 0x6B;
        private const int WhoAmI = 0x75;
    }
}
