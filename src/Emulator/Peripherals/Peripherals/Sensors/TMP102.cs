//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// TI TMP102 temperature sensor, -40 to 125 °C, 0.0625 °C per bit, I2C 0x48 to 0x4B (ADD0 to GND, V+, SDA, SCL).
    /// <list type="bullet">
    /// <item>The pointer's two low bits pick TEMP 00, CONFIG 01 = 0x60A0, TLOW 10 = 75 °C, THIGH 11 = 80 °C; the pointer stays
    /// where it was written, a read gives that register again. Every register is 16 bits, the high byte first.</item>
    /// <item>TEMP and the limits are 12 bits from bit 4 on, or 13 bits from bit 3 on with EM (bit 0 of TEMP is then 1). TEMP
    /// reads 0 until the first conversion, 26 ms after power-on.</item>
    /// <item>CONFIG: OS 15, R1 R0 14 13 (read only, 11), F1 F0 12 11 (faults in a row before ALERT: 1, 2, 4, 6), POL 10, TM 9,
    /// SD 8, CR1 CR0 7 6 (0.25, 1, 4 or 8 conversions a second), AL 5 (read only), EM 4.</item>
    /// <item>Shutdown (SD) stops the conversions; OS written in shutdown starts one, and reads 1 when it is done.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is ALERT. Comparator mode: active from the faults above THIGH until the faults
    /// below TLOW. Interrupt mode: active once at each of those, until any register is read. Active low unless POL.
    /// AL shows the comparator's state with the same polarity.</item>
    /// </list>
    /// </summary>
    [Chip("TMP102", 0x48)]
    public class TMP102 : WordChip
    {
        public TMP102(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => true;

        protected override int Address(byte first) => first & 3;

        protected override void PowerOn()
        {
            Registers[Temp] = 0;
            Registers[Config] = 0x60A0;
            Registers[LowLimit] = 0x4B00;
            Registers[HighLimit] = 0x5000;
            faults = 0;
            hot = false;
            active = false;
            Single(ConversionTime);                             // the first conversion; Sample starts the series after it
            Show();
        }

        protected override int ReadRegister(int register)
        {
            if((Registers[Config] & InterruptMode) != 0 && active)
            {
                active = false;                                 // interrupt mode: a read of any register ends the alert
                Show();
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case Config:
                Registers[Config] = Registers[Config] & (OneShot | 0x6000 | Alert) | value & 0x1FD0;
                if((value & InterruptMode) == 0)
                {
                    active = hot;                               // comparator mode follows the state again
                }
                if((value & Shutdown) == 0)
                {
                    Start();
                }
                else if((value & OneShot) != 0)
                {
                    Registers[Config] &= ~OneShot;              // one conversion, OS reads 0 until it is done
                    Single(ConversionTime);
                }
                else
                {
                    StopSampling();
                }
                Show();
                break;
            case LowLimit:
            case HighLimit:
                Registers[register] = value & ((Registers[Config] & Extended) != 0 ? 0xFFF8 : 0xFFF0);
                break;
            }
        }

        protected override void Sample()
        {
            var extended = (Registers[Config] & Extended) != 0;
            var counts = extended ? Signed(Temperature / 0.0625, 13) << 3 | 1 : Signed(Temperature / 0.0625, 12) << 4;
            Registers[Temp] = counts & 0xFFFF;
            if((Registers[Config] & Shutdown) != 0)
            {
                Registers[Config] |= OneShot;
            }
            Compare(Signed16(Registers[Temp] & ~1), Signed16(Registers[HighLimit]), Signed16(Registers[LowLimit]));
            if(Period == 0 && (Registers[Config] & Shutdown) == 0)
            {
                Start();                                        // the first conversion after power-on: the series begins
            }
        }

        private void Compare(int temperature, int high, int low)
        {
            var needed = new[] { 1, 2, 4, 6 }[Registers[Config] >> 11 & 3];
            var beyond = hot ? temperature < low : temperature >= high;
            faults = beyond ? faults + 1 : 0;
            if(faults >= needed)
            {
                faults = 0;
                hot = !hot;
                active = (Registers[Config] & InterruptMode) == 0 ? hot : true;
            }
            Show();
        }

        private void Start()
        {
            Continuous(new[] { 4.0, 1.0, 0.25, 0.125 }[Registers[Config] >> 6 & 3]);
        }

        private void Show()
        {
            var high = (Registers[Config] & Polarity) != 0;
            Registers[Config] = hot == high ? Registers[Config] | Alert : Registers[Config] & ~Alert;
            Interrupt.Set(active == high);
        }

        private static int Signed16(int value) => (short)(value & 0xFFFF);

        private int faults;
        private bool hot, active;

        private const int Temp = 0, Config = 1, LowLimit = 2, HighLimit = 3;
        private const int OneShot = 0x8000, Polarity = 0x0400, InterruptMode = 0x0200, Shutdown = 0x0100, Alert = 0x0020, Extended = 0x0010;
        private const double ConversionTime = 0.026;
    }
}
