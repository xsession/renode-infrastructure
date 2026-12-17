//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Sensors;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Hynitron CST816S capacitive touch controller (round 1.28" displays and others), I2C address 0x15, one finger with
    /// gestures. 8-bit registers behind an address byte that counts up.
    /// <list type="bullet">
    /// <item>GestureID 01 (00 none, 01 up, 02 down, 03 left, 04 right, 05 single click, 0B double click, 0C long press),
    /// FingerNum 02, XposH 03 (event in bits 7:6: 0 down, 1 up, 2 contact; X[11:8] in bits 3:0), XposL 04, YposH 05, YposL
    /// 06. ChipID A7 = 0xB4, ProjID A8, FwVersion A9.</item>
    /// <item>MotionMask EC (EnDClick bit 0: double clicks are reported; without it a double tap gives two single clicks),
    /// IrqPluseWidth ED (0.1 ms, default 10), NorScanPer EE (10 ms, default 1), MotionSlAngle EF, low-power registers F0-F8
    /// (F4 = 5, F5 = 48, F6 = 3, F7 = 7), AutoSleepTime F9 (s, default 2), IrqCtl FA (EnTest 7, EnTouch 6, EnChange 5,
    /// EnMotion 4, OnceWLP 0), AutoReset FB, LongPressTime FC (default 10), IOCtl FD, DisAutoSleep FE (0: auto sleep on).
    /// A5 = 03 puts it into deep sleep: touches are not seen until the reset pin is pulsed.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is IRQ, high at rest, a low pulse of IrqPluseWidth: with EnTouch when a
    /// finger comes down and at each scan (NorScanPer) while it stays, with EnChange when it moves or lifts, with EnMotion
    /// for a gesture. EnTest pulses at each scan. GPIO input 0 is RST: low holds the chip in reset, the rising edge starts it
    /// with the reset values.</item>
    /// <item>With DisAutoSleep 0 the chip goes into its low-power scan <see cref="AutoSleepTime"/> seconds after the last
    /// touch (<see cref="LowPower"/>); a touch wakes it.</item>
    /// </list>
    /// Use <see cref="Touch"/>, <see cref="Lift"/> or the whole gestures <see cref="Tap"/>, <see cref="DoubleTap"/>,
    /// <see cref="LongPress"/>, <see cref="Swipe"/>; a gesture is reported when the finger lifts.
    /// Not stated in Hynitron's register description, and chosen here: IrqCtl after reset (0x70: touch, change and motion
    /// pulses, which the usual libraries rely on), ProjID (0) and FwVersion (1) of a given panel, register 0x15 (0; one
    /// library reads it as "version"), that I2C is answered in low power and deep sleep, the time from reset to the first
    /// answer (none), and how long a finger is held in the whole gestures (50 ms a tap, 1.5 s a long press, 4 steps of
    /// 30 ms for a swipe). The chip's own gesture recognition from raw movement is not modelled.
    /// </summary>
    public class CST816S : RegisterChip
    {
        public CST816S(IMachine machine) : base(machine)
        {
            Reset();
        }

        /// <summary>The finger is on the panel.</summary>
        public bool Touched { get; private set; }

        /// <summary>The chip is in its low-power scan (auto sleep).</summary>
        public bool LowPower { get; private set; }

        /// <summary>The chip is in deep sleep (A5 = 03).</summary>
        public bool DeepSleep { get; private set; }

        public int AutoSleepTime => Registers[0xF9];

        /// <summary>IRQ pulses so far.</summary>
        public int Pulses { get; private set; }

        public int X => (Registers[0x03] & 0x0F) << 8 | Registers[0x04];

        public int Y => (Registers[0x05] & 0x0F) << 8 | Registers[0x06];

        /// <summary>The finger comes down at, or moves to, (x, y).</summary>
        public void Touch(int x, int y)
        {
            if(!Awake())
            {
                return;
            }
            var down = !Touched;
            Touched = true;
            Report(down ? EventDown : EventContact, x, y);
            if(down)
            {
                Registers[0x01] = 0;
                if(IrqOn(EnTouch))
                {
                    Pulse();
                }
                Scan(++fingerGeneration);
            }
            else if(IrqOn(EnChange))
            {
                Pulse();
            }
        }

        /// <summary>The finger lifts; <paramref name="gesture"/> is what the chip recognised (0 none).</summary>
        public void Lift(int gesture = 0)
        {
            if(!Touched)
            {
                return;
            }
            Touched = false;
            fingerGeneration++;
            Registers[0x02] = 0;
            Registers[0x03] = (byte)(EventUp << 6 | Registers[0x03] & 0x0F);
            Registers[0x01] = (byte)gesture;
            if(IrqOn(EnChange) || gesture != 0 && IrqOn(EnMotion))
            {
                Pulse();
            }
            SleepLater();
        }

        public void Tap(int x, int y)
        {
            Touch(x, y);
            After(TapTime, () => Lift(Single));
        }

        /// <summary>Two taps; the second is reported as a double click when MotionMask allows it.</summary>
        public void DoubleTap(int x, int y)
        {
            Touch(x, y);
            After(TapTime, () =>
            {
                Lift(Single);
                After(TapTime, () =>
                {
                    Touch(x, y);
                    After(TapTime, () => Lift((Registers[0xEC] & 1) != 0 ? Double : Single));
                });
            });
        }

        public void LongPress(int x, int y)
        {
            Touch(x, y);
            After(LongTime, () => Lift(Long));
        }

        /// <summary>A swipe from (x, y): up, down, left or right, 4 steps of <paramref name="step"/> pixels.</summary>
        public void Swipe(int x, int y, string direction, int step = 20)
        {
            int dx = 0, dy = 0, id;
            switch(direction.ToLowerInvariant())
            {
            case "up": dy = -step; id = 1; break;
            case "down": dy = step; id = 2; break;
            case "left": dx = -step; id = 3; break;
            case "right": dx = step; id = 4; break;
            default: throw new ArgumentException("up, down, left or right");
            }
            Touch(x, y);
            for(var i = 1; i <= 4; i++)
            {
                var k = i;
                After(SwipeStep * k, () => Touch(x + k * dx, y + k * dy));
            }
            After(SwipeStep * 5, () => Lift(id));
        }

        public override void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == !inReset)
            {
                return;
            }
            inReset = !value;
            if(inReset)
            {
                fingerGeneration++;
                sleepGeneration++;
            }
            else
            {
                Reset();
            }
        }

        public override byte[] Read(int count = 1)
        {
            return inReset ? new byte[count] : base.Read(count);
        }

        public override void Write(byte[] data)
        {
            if(!inReset)
            {
                base.Write(data);
            }
        }

        protected override void PowerOn()
        {
            Registers[0xA7] = ChipId;
            Registers[0xA8] = 0x00;
            Registers[0xA9] = 0x01;
            Registers[0x03] = EventNone << 6;
            Registers[0xED] = 10;
            Registers[0xEE] = 1;
            Registers[0xF4] = 5;
            Registers[0xF5] = 48;
            Registers[0xF6] = 3;
            Registers[0xF7] = 7;
            Registers[0xF9] = 2;
            Registers[0xFA] = 0x70;
            Registers[0xFC] = 10;
            Touched = false;
            LowPower = false;
            DeepSleep = false;
            fingerGeneration++;
            Interrupt.Set(true);
            SleepLater();
            TestPulses(++testGeneration);
        }

        protected override void Sample()
        {
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case 0xA7:
            case 0xA8:
            case 0xA9:
                return;                                                         // identity: read only
            case 0xA5:
                if(value == 0x03)
                {
                    DeepSleep = true;
                    Touched = false;
                    fingerGeneration++;
                    sleepGeneration++;
                }
                break;
            case 0xF9:
                value = Math.Max((byte)1, value);
                break;
            }
            Registers[register] = value;
            if(register == 0xFE || register == 0xF9)
            {
                SleepLater();
            }
            if(register == 0xFA && (value & EnTest) != 0)
            {
                TestPulses(++testGeneration);
            }
        }

        private bool Awake()
        {
            if(inReset || DeepSleep)
            {
                return false;
            }
            LowPower = false;                                                   // a touch wakes the low-power scan
            sleepGeneration++;
            return true;
        }

        private void Report(int evt, int x, int y)
        {
            x = Math.Max(0, Math.Min(0xFFF, x));
            y = Math.Max(0, Math.Min(0xFFF, y));
            Registers[0x02] = 1;
            Registers[0x03] = (byte)(evt << 6 | x >> 8);
            Registers[0x04] = (byte)x;
            Registers[0x05] = (byte)(y >> 8);
            Registers[0x06] = (byte)y;
        }

        private void Scan(int generation)
        {
            After(ScanPeriod, () =>
            {
                if(generation != fingerGeneration || !Touched)
                {
                    return;
                }
                Registers[0x03] = (byte)(EventContact << 6 | Registers[0x03] & 0x0F);
                if(IrqOn(EnTouch))
                {
                    Pulse();
                }
                Scan(generation);
            });
        }

        private void TestPulses(int generation)
        {
            if((Registers[0xFA] & EnTest) == 0)
            {
                return;
            }
            After(ScanPeriod, () =>
            {
                if(generation == testGeneration && (Registers[0xFA] & EnTest) != 0 && !inReset)
                {
                    Pulse();
                    TestPulses(generation);
                }
            });
        }

        private void SleepLater()
        {
            var mine = ++sleepGeneration;
            if(Registers[0xFE] != 0 || Touched)
            {
                return;
            }
            After(Math.Max(1, (int)Registers[0xF9]), () =>
            {
                if(mine == sleepGeneration && !Touched && Registers[0xFE] == 0 && !inReset)
                {
                    LowPower = true;
                    this.Log(LogLevel.Debug, "Auto sleep");
                }
            });
        }

        private bool IrqOn(int bit) => (Registers[0xFA] & bit) != 0;

        private void Pulse()
        {
            Pulses++;
            Interrupt.Set(false);
            var mine = ++pulseGeneration;
            After(Math.Max(1, (int)Registers[0xED]) * 1e-4, () =>
            {
                if(mine == pulseGeneration)
                {
                    Interrupt.Set(true);
                }
            });
        }

        private void After(double seconds, Action action)
        {
            PartTime.After(machine, seconds, action);
        }

        private double ScanPeriod => Math.Max(1, (int)Registers[0xEE]) * 0.010;

        private bool inReset;
        private int fingerGeneration;
        private int sleepGeneration;
        private int testGeneration;
        private int pulseGeneration;

        private const byte ChipId = 0xB4;
        private const int EventDown = 0, EventUp = 1, EventContact = 2, EventNone = 3;
        private const int EnTest = 0x80, EnTouch = 0x40, EnChange = 0x20, EnMotion = 0x10;
        private const int Single = 0x05, Double = 0x0B, Long = 0x0C;
        private const double TapTime = 0.050, LongTime = 1.5, SwipeStep = 0.030;
    }
}
