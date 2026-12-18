//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Kionix (ROHM) KX134-1211 accelerometer, ±8/16/32/64 g, I2C 0x1F or 0x1E, or SPI (bit 7 of the first byte reads). Facts
    /// from Linux kionix-kx022a.h/.c and the SparkFun KX13X library:
    /// <list type="bullet">
    /// <item>WHO_AM_I 13 = 0x46, COTR 12 = 0x55. XOUT_L..ZOUT_H 08-0D, signed 16 bits, low byte first: 4096/2048/1024/512 LSB
    /// per g for GSEL 0-3.</item>
    /// <item>CNTL1 1B: PC1 7 (operating), RES 6, DRDYE 5, GSEL 4..3. CNTL2 1C: SRST 7 (a reset, the bit reads 1 for 2 ms).
    /// ODCNTL 21: OSA 3..0, 0.781 Hz × 2^OSA (reset 0x06, 50 Hz, from a Kionix application note's summary).</item>
    /// <item>INS2 17: DRDY 4. STATUS_REG 19: INT 4. INT_REL 1A: reading it releases latched interrupts and clears INS2.
    /// INC1 22: IEN1 5, IEA1 4 (1 active high), IEL1 3 (1 pulsed). INC4 25: DRDYI1 4 routes data ready to INT1
    /// (<see cref="SensorChip.Interrupt"/>).</item>
    /// </list>
    /// Not found in the sources opened: what RES changes (the resolution of the outputs is kept at 16 bits here) and the other
    /// reset values (0 here). DRDY is cleared by INT_REL
    /// and also by reading ZOUT_H (SparkFun: "cleared automatically on read"). FIFO, tilt, tap, wake-up and the filters are only
    /// storage.
    /// </summary>
    [Chip("KX134", 0x1F)]
    public class KX134 : RegisterChip
    {
        public KX134(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("g", -64, 64)] public double AccelerationX { get; set; }
        [Measures("g", -64, 64)] public double AccelerationY { get; set; }
        [Measures("g", -64, 64)] public double AccelerationZ { get; set; } = 1;

        protected override bool InterruptUsed => Bit(Inc1, 5) && Bit(Inc4, 4);

        protected override void PowerOn()
        {
            Registers[0x12] = 0x55;
            Registers[0x13] = 0x46;
            Registers[Odcntl] = 0x06;
            resetUntil = 0;
            ShowPin();
        }

        protected override byte ReadRegister(int register)
        {
            if(register == Cntl2 && resetUntil > 0)
            {
                if(Now < resetUntil)
                {
                    return 0x80;
                }
                resetUntil = 0;
            }
            var value = Registers[register];
            if(register == 0x1A || register == 0x0D)
            {
                Put(0x17, 4, false);
                Put(0x19, 4, false);
                ShowPin();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register < 0x1B || register > 0x7F)
            {
                return;
            }
            if(register == Cntl2 && (value & 0x80) != 0)
            {
                StopSampling();
                Reset();
                resetUntil = Now + 0.002;
                return;
            }
            Registers[register] = value;
            if(register == Cntl1 || register == Odcntl)
            {
                if(Bit(Cntl1, 7))
                {
                    Continuous(1 / (0.781 * (1 << Bits(Odcntl, 0, 4))));
                }
                else
                {
                    StopSampling();
                }
            }
            ShowPin();
        }

        protected override void Sample()
        {
            var perG = 4096.0 / (1 << Bits(Cntl1, 3, 2));
            var axes = new[] { AccelerationX, AccelerationY, AccelerationZ };
            for(var i = 0; i < 3; i++)
            {
                Little(0x08 + 2 * i, Signed(axes[i] * perG, 16));
            }
            if(Bit(Cntl1, 5))
            {
                Put(0x17, 4, true);
                Put(0x19, 4, true);
            }
            ShowPin();
            if(Bit(Inc1, 3))
            {
                Put(0x19, 4, false);                                    // pulsed: no latch
                ShowPin();
            }
        }

        private void ShowPin()
        {
            var active = Bit(Inc1, 5) && Bit(Inc4, 4) && Bit(0x17, 4);
            Interrupt.Set(active == Bit(Inc1, 4));
        }

        private double resetUntil;

        private const int Cntl1 = 0x1B;
        private const int Cntl2 = 0x1C;
        private const int Odcntl = 0x21;
        private const int Inc1 = 0x22;
        private const int Inc4 = 0x25;
    }
}
