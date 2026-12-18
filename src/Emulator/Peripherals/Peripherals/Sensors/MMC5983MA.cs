//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// MEMSIC MMC5983MA magnetometer, ±8 G, I2C 0x30, or SPI (the first byte: bit 7 reads, bits 5..0 the address). Data sheet
    /// rev A, SparkFun MMC5983MA library:
    /// <list type="bullet">
    /// <item>00-05 X, Y, Z bits 17..2 (high byte first), 06 XYZout2 with bits 1..0 of X (7..6), Y (5..4), Z (3..2): unsigned,
    /// 131072 at no field, 16384 counts per gauss (18 bits; 16 bits: 32768 and 4096). 07 temperature: -75 °C at 0, about
    /// 0.8 °C per LSB (SparkFun: 200/255). 2F product ID 0x30.</item>
    /// <item>08 status: Meas_M_Done 0, Meas_T_Done 1, OTP_Rd_Done 4. A done bit turns 0 when the next measurement of its kind
    /// is started; writing 1 to it clears its interrupt.</item>
    /// <item>Internal control 0-3 (09-0C) are write-only (read 0): Ctrl0 TM_M 0, TM_T 1, INT_meas_done_en 2, SET 3, RESET 4,
    /// Auto_SR_en 5, OTP_Read 6; Ctrl1 BW 1..0 (8, 4, 2, 0.5 ms), SW_RST 7 (a power-on reset, 10 ms); Ctrl2 Cm_freq 2..0
    /// (off, 1, 10, 20, 50, 100, 200, 1000 Hz), Cmm_en 3.</item>
    /// </list>
    /// Not found in the sources opened: the temperature measurement time (8 ms here), the INT pin's polarity (here
    /// <see cref="SensorChip.Interrupt"/> goes high when a measurement with INT_meas_done_en is done, until 1 is written to its
    /// status bit), and whether OTP_Rd_Done reads 1 after power-on (it does here: the OTP is read at power-up). The axes
    /// inhibit bits, SET/RESET (no offset is modelled), the periodic set and self-test are only storage.
    /// </summary>
    [Chip("MMC5983MA", 0x30)]
    public class MMC5983MA : RegisterChip
    {
        public MMC5983MA(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("uT", -800, 800)] public double MagneticFieldX { get; set; } = 20;
        [Measures("uT", -800, 800)] public double MagneticFieldY { get; set; }
        [Measures("uT", -800, 800)] public double MagneticFieldZ { get; set; } = -40;
        [Measures("degC", -40, 105)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => interruptEnabled;

        protected override void PowerOn()
        {
            Registers[0x2F] = 0x30;
            Registers[Status] = 0x10;
            Registers[0x06] = 0;
            for(var i = 0; i < 6; i++)
            {
                Registers[i] = (byte)(i % 2 == 0 ? 0x80 : 0x00);
            }
            interruptEnabled = false;
            bandwidth = frequency = 0;
            continuous = false;
            pendingField = pendingTemperature = false;
            Interrupt.Unset();
        }

        protected override int SpiAddress(byte first) => first & 0x3F;

        protected override byte ReadRegister(int register) => register >= 0x09 && register <= 0x0C ? (byte)0 : Registers[register];

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case Status:
                Registers[Status] &= (byte)~(value & 0x03);
                ShowPin();
                break;
            case 0x09:
                interruptEnabled = (value & 0x04) != 0;
                if((value & 0x01) != 0)
                {
                    Put(Status, 0, false);
                    pendingField = true;
                    Single(MeasurementTime);
                }
                else if((value & 0x02) != 0)
                {
                    Put(Status, 1, false);
                    pendingTemperature = true;
                    Single(0.008);
                }
                ShowPin();
                break;
            case 0x0A:
                if((value & 0x80) != 0)
                {
                    StopSampling();
                    Reset();
                    return;
                }
                bandwidth = value & 3;
                break;
            case 0x0B:
                frequency = value & 7;
                continuous = (value & 0x08) != 0 && frequency != 0;
                if(continuous)
                {
                    Continuous(1.0 / new[] { 1, 1, 10, 20, 50, 100, 200, 1000 }[frequency]);
                }
                else if(Period > 0)
                {
                    StopSampling();
                }
                break;
            }
        }

        protected override void Sample()
        {
            if(pendingTemperature && !continuous)
            {
                pendingTemperature = false;
                Registers[0x07] = (byte)Unsigned((Temperature + 75) * 255 / 200, 8);
                Put(Status, 1, true);
                ShowPin();
                return;
            }
            pendingField = false;
            var fields = new[] { MagneticFieldX, MagneticFieldY, MagneticFieldZ };
            var low = 0;
            for(var i = 0; i < 3; i++)
            {
                var raw = Unsigned(131072 + fields[i] / 100 * 16384, 18);
                Registers[2 * i] = (byte)(raw >> 10);
                Registers[2 * i + 1] = (byte)(raw >> 2);
                low |= (raw & 3) << 6 - 2 * i;
            }
            Registers[0x06] = (byte)low;
            Put(Status, 0, true);
            ShowPin();
        }

        private void ShowPin()
        {
            Interrupt.Set(interruptEnabled && (Registers[Status] & 0x03) != 0);
        }

        private double MeasurementTime => new[] { 0.008, 0.004, 0.002, 0.0005 }[bandwidth];

        private bool interruptEnabled, continuous, pendingField, pendingTemperature;
        private int bandwidth, frequency;

        private const int Status = 0x08;
    }
}
