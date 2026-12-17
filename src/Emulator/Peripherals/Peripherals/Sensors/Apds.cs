//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Broadcom (Avago) APDS-9960 proximity, ambient light, colour and gesture sensor, I2C 0x39. Registers: 80 ENABLE, 81
    /// ATIME, 83 WTIME, 84-87 light thresholds, 89 and 8B proximity thresholds, 8C PERS, 8D CONFIG1, 8E PPULSE, 8F CONTROL,
    /// 90 CONFIG2, 92 ID (AB), 93 STATUS, 94-9B clear, red, green, blue, 9C PDATA, 9D-9F proximity offsets and CONFIG3,
    /// A0-AB gesture settings, AE GFLVL, AF GSTATUS, E4-E7 interrupt clears by address, FC-FF the gesture FIFO (reading FF
    /// takes a data set out; a page read wraps from FF to FC).
    /// <para>One cycle is proximity, then light, then the wait; with GEN and GMODE the gesture engine runs instead, a data set
    /// every 1.39 ms (0.70 ms for one pair) plus GWTIME. GMODE is set when PDATA reaches GPENTH; the engine ends when the
    /// unmasked diodes are at or below GEXTH GEXPERS times (never when GEXTH is 0).</para>
    /// <para>Light: 23.6 clear counts per uW/cm2 at 16x (data sheet, white LED of 560 nm), taken for 10 cycles; 1 uW/cm2
    /// of 560 nm is 6.796 lx. For a white thing red, green and blue have a third of clear each (the sheet gives no split);
    /// <see cref="Red"/>, <see cref="Green"/> and <see cref="Blue"/> scale them.</para>
    /// <para>Reflection: the sheet's 90 % grey card of 73 x 83 mm gives PDATA 120 at 100 mm and 10 without an object (4x, 8
    /// pulses of 8 us, 100 mA); the model takes 10 + 110 (100 mm / <see cref="Distance"/>)^2, half of it on each of the
    /// opposite diodes, and scales it with gain, pulses, pulse length, current and boost. <see cref="Gesture"/> passes a hand
    /// over the sensor: the diode on the side named gets the light first, which the Arduino, Adafruit and SparkFun libraries
    /// read as that direction (the sheet's figure names the motion after the other side). Not modelled: the proximity
    /// diode masks, the low power clock, sleep after interrupt, analog saturation apart from a result above 255.</para>
    /// </summary>
    [Chip("APDS9960", 0x39)]
    public class APDS9960 : RegisterChip
    {
        public APDS9960(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 40000)] public double Illuminance { get; set; } = 250.0;
        [Measures("%", 0, 100)] public double Red { get; set; } = 100.0;
        [Measures("%", 0, 100)] public double Green { get; set; } = 100.0;
        [Measures("%", 0, 100)] public double Blue { get; set; } = 100.0;
        /// <summary>The grey card above the sensor; far away is no object.</summary>
        [Measures("mm", 20, 250)] public double Distance { get; set; } = 1000.0;

        /// <summary>A hand passes over the sensor towards "up", "down", "left" or "right", at a height in mm.</summary>
        public void Gesture(string direction, double seconds = 0.5, double height = 50)
        {
            var index = Array.IndexOf(new[] { "up", "down", "left", "right" }, direction.ToLowerInvariant());
            if(index < 0 || seconds <= 0 || height <= 0)
            {
                throw new RecoverableException("Gesture needs up, down, left or right, a time and a height");
            }
            Update();
            sweepFirst = index;
            sweepStart = Now;
            sweepTime = seconds;
            sweepPeak = 55 * Math.Pow(100 / height, 2);
        }

        protected override bool InterruptUsed => Bit(ENABLE, 4) || Bit(ENABLE, 5) || Bit(GCONF4, 1) || Bits(CONFIG2, 6, 2) != 0;

        protected override void PowerOn()
        {
            Registers[ATIME] = 0xFF;
            Registers[WTIME] = 0xFF;
            Registers[CONFIG1] = 0x40;
            Registers[PPULSE] = 0x40;
            Registers[CONFIG2] = 0x01;
            Registers[GPULSE] = 0x40;
            Registers[0x92] = 0xAB;
            fifo.Clear();
            next = double.MaxValue;
            starting = true;
            lightOutside = proximityOutside = exits = 0;
            sweepStart = double.MinValue;
            Interrupt.Set(true);
        }

        protected override int Address(byte first)
        {
            switch(first)
            {
            case 0xE4:
                Put(STATUS, 4, true);
                Put(STATUS, 5, true);
                break;
            case 0xE5:
                Registers[STATUS] &= 0x9F;
                break;
            case 0xE6:
                Registers[STATUS] &= 0x6F;
                break;
            case 0xE7:
                Registers[STATUS] &= 0x0F;
                break;
            }
            Pin();
            return first;
        }

        protected override int Next(int register) => register == 0xFF ? 0xFC : register + 1 & 0xFF;

        protected override byte ReadRegister(int register)
        {
            if(register >= 0xFC)
            {
                var set = fifo.Count > 0 ? fifo.Peek() : new byte[4];
                if(register == 0xFF && fifo.Count > 0)
                {
                    fifo.Dequeue();
                    if(fifo.Count == 0)
                    {
                        Put(STATUS, 2, false);
                        if(!Bit(GCONF4, 0))
                        {
                            Put(GSTATUS, 0, false);
                        }
                        Pin();
                    }
                }
                return set[register - 0xFC];
            }
            var value = register == 0xAE ? (byte)fifo.Count : Registers[register];
            if(register >= 0x94 && register <= 0x9B)
            {
                Put(STATUS, 0, false);
            }
            if(register == PDATA)
            {
                Put(STATUS, 1, false);
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case ENABLE:
                var before = Registers[ENABLE];
                Registers[ENABLE] = (byte)(value & 0x7F);
                if((value & 4) == 0)
                {
                    Put(STATUS, 6, false);
                }
                if((value & 2) == 0)
                {
                    Put(STATUS, 7, false);
                }
                if(before != Registers[ENABLE])
                {
                    Restart();
                }
                Pin();
                break;
            case GCONF4:
                if((value & 4) != 0)
                {
                    fifo.Clear();
                    Registers[GSTATUS] = 0;
                    Put(STATUS, 2, false);
                }
                var mode = Bit(GCONF4, 0);
                Registers[GCONF4] = (byte)(value & 0x03);
                if(mode && (value & 1) == 0)
                {
                    Leave();
                }
                if(mode != ((value & 1) != 0))
                {
                    Restart();
                }
                Pin();
                break;
            case 0x92: case STATUS: case PDATA: case 0xAE: case GSTATUS:
                break;
            default:
                if(register < 0x94 || register > 0x9B && register < 0xE4)
                {
                    Registers[register] = value;
                }
                break;
            }
        }

        protected override void Sample()
        {
            var now = Now + 1e-9;
            var steps = 0;
            while(next <= now)
            {
                if(++steps > 100000)
                {
                    next = now;                                         // a long silence: the old data sets are lost anyway
                }
                var at = next;
                if(!Bit(ENABLE, 0))
                {
                    next = double.MaxValue;
                }
                else if(Bit(ENABLE, 6) && Bit(GCONF4, 0))
                {
                    GestureSet(at);
                    next = at + (Bits(GCONF3, 0, 2) == 1 || Bits(GCONF3, 0, 2) == 2 ? 696.6e-6 : 1.39e-3)
                              + new[] { 0, 2.8, 5.6, 8.4, 14.0, 22.4, 30.8, 39.2 }[Bits(GCONF2, 0, 3)] * 1e-3;
                    starting = true;
                }
                else if(Bits(ENABLE, 1, 2) == 0 && !Bit(ENABLE, 6))
                {
                    next = double.MaxValue;                             // nothing to measure
                }
                else if(starting)
                {
                    starting = false;
                    var proximity = Bit(ENABLE, 2) || Bit(ENABLE, 6)
                        ? new[] { 40.8, 44.9, 53.0, 69.4 }[Bits(PPULSE, 6, 2)] + 796.6
                          + (Bits(PPULSE, 0, 6) + 1) * new[] { 28.6, 36.73, 53.1, 85.7 }[Bits(PPULSE, 6, 2)] : 0;
                    next = at + proximity * 1e-6 + (Bit(ENABLE, 1) ? Cycles * 2.78e-3 : 0);
                }
                else
                {
                    starting = true;
                    Results(at);
                    next = at + (Bit(ENABLE, 3) ? (256 - Registers[WTIME]) * 2.78e-3 * (Bit(CONFIG1, 1) ? 12 : 1) : 0);
                }
            }
            Pin();
            if(next != double.MaxValue)
            {
                Single(Math.Max(0, next - Now));
            }
        }

        private void Restart()
        {
            StopSampling();
            starting = true;
            next = Bit(ENABLE, 0) ? Now : double.MaxValue;
            if(next != double.MaxValue)
            {
                Single(0);
            }
        }

        private void Results(double at)
        {
            if(Bit(ENABLE, 2) || Bit(ENABLE, 6))
            {
                var raw = 2 * Reflection(at, -1) * Scale(Bits(CONTROL, 2, 2), PPULSE, Bits(CONTROL, 6, 2))
                          - Offset(Registers[0x9D]) - Offset(Registers[0x9E]);
                var value = Clamp(raw, 0, 255);
                if(Bit(ENABLE, 6) && value >= Registers[0xA0])
                {
                    Registers[GCONF4] |= 1;                             // the gesture engine starts
                }
                if(Bit(ENABLE, 2))
                {
                    Registers[PDATA] = (byte)value;
                    Put(STATUS, 1, true);
                    if(raw > 255)
                    {
                        Put(STATUS, 6, true);
                    }
                    proximityOutside = value < Registers[0x89] || value > Registers[0x8B] ? proximityOutside + 1 : 0;
                    if(proximityOutside >= Math.Max(1, Bits(PERS, 4, 4)))
                    {
                        Put(STATUS, 5, true);
                    }
                }
            }
            if(Bit(ENABLE, 1))
            {
                var most = Math.Min(65535, 1025 * Cycles);
                var white = Illuminance * Responsivity * Cycles * new[] { 1, 4, 16, 64 }[Bits(CONTROL, 0, 2)] / 3;
                var colour = new[] { white * Red / 100, white * Green / 100, white * Blue / 100 };
                var clear = colour[0] + colour[1] + colour[2];
                Little(0x94, Clamp(clear, 0, most));
                for(var i = 0; i < 3; i++)
                {
                    Little(0x96 + 2 * i, Clamp(colour[i], 0, most));
                }
                Put(STATUS, 0, true);
                if(clear >= most)
                {
                    Put(STATUS, 7, true);
                }
                var value = Registers[0x94] | Registers[0x95] << 8;
                var setting = Bits(PERS, 0, 4);
                lightOutside = value < (Registers[0x84] | Registers[0x85] << 8) || value > (Registers[0x86] | Registers[0x87] << 8) ? lightOutside + 1 : 0;
                if(setting == 0 || lightOutside >= (setting <= 3 ? setting : 5 * (setting - 3)))
                {
                    Put(STATUS, 4, true);
                }
            }
        }

        private void GestureSet(double at)
        {
            var scale = Scale(Bits(GCONF2, 5, 2), GPULSE, Bits(GCONF2, 3, 2));
            var dimensions = Bits(GCONF3, 0, 2);
            var set = new byte[4];
            var saturated = false;
            for(var i = 0; i < 4; i++)
            {
                if(dimensions == 1 && i >= 2 || dimensions == 2 && i < 2)
                {
                    continue;
                }
                var raw = Reflection(at, i) * scale - Offset(Registers[new[] { 0xA4, 0xA5, 0xA7, 0xA9 }[i]]);
                saturated |= raw > 255;
                set[i] = (byte)Clamp(raw, 0, 255);
            }
            if(saturated)
            {
                Put(STATUS, 6, true);
            }
            if(fifo.Count >= 32)
            {
                Put(GSTATUS, 1, true);
            }
            else
            {
                fifo.Enqueue(set);
            }
            if(fifo.Count >= new[] { 1, 4, 8, 16 }[Bits(GCONF1, 6, 2)])
            {
                Put(GSTATUS, 0, true);
                Put(STATUS, 2, true);
            }
            var below = true;
            for(var i = 0; i < 4; i++)
            {
                below &= Bit(GCONF1, 5 - i) || set[i] <= Registers[0xA1];
            }
            exits = Registers[0xA1] != 0 && below ? exits + 1 : 0;
            if(exits >= new[] { 1, 2, 4, 7 }[Bits(GCONF1, 0, 2)])
            {
                Registers[GCONF4] &= 0xFE;
                Leave();
            }
        }

        /// <summary>The engine ends: without valid data the FIFO is emptied, with it the last interrupt comes.</summary>
        private void Leave()
        {
            exits = 0;
            if(!Bit(GSTATUS, 0))
            {
                fifo.Clear();
            }
            else
            {
                Put(STATUS, 2, true);
            }
        }

        /// <summary>The counts of one diode (U, D, L, R) at 4x, 8 pulses of 8 us and 100 mA, or of a pair with -1.</summary>
        private double Reflection(double at, int diode)
        {
            var light = 5 + 55 * Math.Pow(100 / Math.Max(1, Distance), 2);
            var time = at - sweepStart;
            if(time < 0 || time > sweepTime)
            {
                return light;
            }
            var width = sweepTime / 6;
            var shift = diode == sweepFirst ? width / 3 : diode == (sweepFirst ^ 1) ? -width / 3 : 0;
            if(diode < 0)
            {
                return light + sweepPeak * Math.Exp(-Math.Pow((time - sweepTime / 2) / width, 2));
            }
            return light + sweepPeak * Math.Exp(-Math.Pow((time - sweepTime / 2 + shift) / width, 2));
        }

        private double Scale(int gain, int pulses, int drive)
        {
            return (1 << gain) / 4.0 * (Bits(pulses, 0, 6) + 1) / 8 * (4 << Bits(pulses, 6, 2)) / 8 * (8 >> drive) / 8
                   * new[] { 1, 1.5, 2, 3 }[Bits(CONFIG2, 4, 2)];
        }

        private static double Offset(byte value) => (value & 0x80) != 0 ? -(value & 0x7F) : value & 0x7F;

        private void Pin()
        {
            var low = Bit(STATUS, 4) && Bit(ENABLE, 4) || Bit(STATUS, 5) && Bit(ENABLE, 5) || Bit(STATUS, 2) && Bit(GCONF4, 1)
                      || Bit(STATUS, 7) && Bit(CONFIG2, 6) || Bit(STATUS, 6) && Bit(CONFIG2, 7);
            Interrupt.Set(!low);
        }

        private int Cycles => 256 - Registers[ATIME];

        private readonly Queue<byte[]> fifo = new Queue<byte[]>();
        private double next, sweepStart, sweepTime, sweepPeak;
        private int sweepFirst, lightOutside, proximityOutside, exits;
        private bool starting;

        private const double Responsivity = 23.6 / (6.796 * 10 * 16);    // clear counts per lux, cycle and gain
        private const int ENABLE = 0x80, ATIME = 0x81, WTIME = 0x83, PERS = 0x8C, CONFIG1 = 0x8D, PPULSE = 0x8E, CONTROL = 0x8F,
                          CONFIG2 = 0x90, STATUS = 0x93, PDATA = 0x9C, GCONF1 = 0xA2, GCONF2 = 0xA3, GPULSE = 0xA6, GCONF3 = 0xAA,
                          GCONF4 = 0xAB, GSTATUS = 0xAF;
    }

    /// <summary>
    /// Broadcom APDS-9999 proximity and colour sensor, I2C 0x52. Registers: 00 MAIN_CTRL (sleep after interrupt, reset, RGB
    /// mode, light and proximity enable), 01 VCSEL, 02 pulses, 03 proximity resolution and rate, 04 light resolution and
    /// rate, 05 gain, 06 PART_ID (C2), 07 MAIN_STATUS (cleared by reading, but the logic bit), 08-09 proximity, 0A-15 IR,
    /// green, blue, red (3 bytes each), 19 INT_CFG, 1A persistence, 1B-1E proximity thresholds, 1F-20 cancellation, 21-27
    /// light thresholds and variance.
    /// <para>Lux is green times the sheet's lux per count for gain and resolution. For a white thing red and blue count as
    /// much as green (the sheet's responsivities for the three LEDs are near equal; it gives no white split), the IR channel
    /// a quarter of it (no source). Proximity: 90 counts for the sheet's 18 % grey card at 30 mm (32 pulses, 10 mA, 11
    /// bits), here 90 (30 mm / <see cref="Distance"/>)^2 scaled with pulses and current (25 mA = 2.5x) and halved for each
    /// bit less; no crosstalk. VCSEL current codes other than 2 (10 mA) and 3 (25 mA) are not described; they count as
    /// 10 mA. A proximity measurement takes the time of its rate.</para>
    /// </summary>
    [Chip("APDS9999", 0x52)]
    public class APDS9999 : RegisterChip
    {
        public APDS9999(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("lx", 0, 47000)] public double Illuminance { get; set; } = 250.0;
        [Measures("%", 0, 100)] public double Red { get; set; } = 100.0;
        [Measures("%", 0, 100)] public double Green { get; set; } = 100.0;
        [Measures("%", 0, 100)] public double Blue { get; set; } = 100.0;
        [Measures("mm", 20, 100)] public double Distance { get; set; } = 1000.0;

        protected override bool InterruptUsed => (Registers[INT_CFG] & 0x07) != 0;

        protected override void PowerOn()
        {
            Registers[0x01] = 0x36;
            Registers[0x02] = 0x08;
            Registers[PS_RATE] = 0x05;
            Registers[LS_RATE] = 0x22;
            Registers[LS_GAIN] = 0x01;
            Registers[0x06] = 0xC2;
            Registers[STATUS] = 0x20;
            Registers[INT_CFG] = 0x10;
            Little(0x1B, 0x07FF);
            Little(0x21, 0x0FFFFF, 3);
            lightDue = proximityDue = double.MaxValue;
            lightOutside = proximityOutside = lastLight = 0;
            Interrupt.Set(true);
        }

        protected override byte ReadRegister(int register)
        {
            var value = Registers[register];
            if(register == STATUS)
            {
                Registers[STATUS] &= 0x04;
                if(Bit(CTRL, 5) && (value & 0x10) != 0)
                {
                    Put(CTRL, 1, false);
                    lightDue = double.MaxValue;
                }
                if(Bit(CTRL, 6) && (value & 0x02) != 0)
                {
                    Put(CTRL, 0, false);
                    proximityDue = double.MaxValue;
                }
                Pin();
                Plan();
            }
            return value;
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case CTRL:
                if((value & 0x10) != 0)
                {
                    Reset();
                    return;
                }
                var before = Registers[CTRL];
                Registers[CTRL] = (byte)(value & 0x67);
                if(((before ^ value) & 0x06) != 0)
                {
                    lightDue = (value & 2) != 0 ? Now + LightPeriod : double.MaxValue;
                }
                if(((before ^ value) & 0x01) != 0)
                {
                    proximityDue = (value & 1) != 0 ? Now + ProximityPeriod : double.MaxValue;
                }
                break;
            case 0x01: case 0x02: case PS_RATE: case 0x1F: case 0x20:
                Registers[register] = register == PS_RATE ? (byte)(value & 0x1F) : value;
                proximityDue = Bit(CTRL, 0) ? Now + ProximityPeriod : double.MaxValue;
                break;
            case LS_RATE: case LS_GAIN:
                Registers[register] = (byte)(value & (register == LS_RATE ? 0x77 : 0x07));
                lightDue = Bit(CTRL, 1) ? Now + LightPeriod : double.MaxValue;
                break;
            case INT_CFG:
                Registers[register] = (byte)(value & 0x3F);
                lightOutside = proximityOutside = 0;
                Pin();
                break;
            default:
                if(register >= 0x1A && register <= 0x27)
                {
                    Registers[register] = value;
                }
                break;
            }
            Plan();
        }

        protected override void Sample()
        {
            var now = Now + 1e-9;
            if(now >= lightDue)
            {
                lightDue += LightPeriod * Math.Max(1, Math.Ceiling((now - lightDue) / LightPeriod));
                Light();
            }
            if(now >= proximityDue)
            {
                proximityDue += ProximityPeriod * Math.Max(1, Math.Ceiling((now - proximityDue) / ProximityPeriod));
                Proximity();
            }
            Pin();
            Plan();
        }

        private void Light()
        {
            var resolution = Math.Min(5, Bits(LS_RATE, 4, 3));
            var gain = Math.Min(4, Bits(LS_GAIN, 0, 3));
            var green = Illuminance / (resolution == 5 ? LuxPerCount[gain, 4] * 8 : LuxPerCount[gain, resolution]);
            var bits = new[] { 20, 19, 18, 17, 16, 13 }[resolution];
            var counts = new[] { green / 4, green * Green / 100, green * Blue / 100, green * Red / 100 };
            for(var i = 0; i < 4; i++)
            {
                Little(0x0A + 3 * i, i == 0 || i == 1 || Bit(CTRL, 2) ? Unsigned(counts[i], bits) : 0, 3);
            }
            Put(STATUS, 3, true);
            var source = Bits(INT_CFG, 4, 2);
            var value = Three(new[] { 0x0A, 0x0D, 0x13, 0x10 }[source]);
            var outside = Bit(INT_CFG, 3) ? Math.Abs(value - lastLight) > 8 << Bits(0x27, 0, 3) : value > Three(0x21) || value < Three(0x24);
            lastLight = value;
            lightOutside = outside ? lightOutside + 1 : 0;
            if(Bit(INT_CFG, 2) && lightOutside > Bits(0x1A, 4, 4))
            {
                Put(STATUS, 4, true);
            }
        }

        private void Proximity()
        {
            var bits = 8 + Bits(PS_RATE, 3, 2);
            var current = Bits(0x01, 0, 3) == 3 ? 2.5 : 1;
            var raw = 90 * Math.Pow(30 / Math.Max(1, Distance), 2) * Registers[0x02] / 32 * current / (1 << 11 - bits);
            var most = (1 << bits) - 1;
            var value = raw >= most ? most : Math.Max(0, (int)Math.Round(raw) - ((Registers[0x20] & 7) << 8 | Registers[0x1F]));
            Little(0x08, value | (raw > most ? 0x0800 : 0));
            Put(STATUS, 0, true);
            var high = value > (Registers[0x1B] | Registers[0x1C] << 8);
            var low = value < (Registers[0x1D] | Registers[0x1E] << 8);
            proximityOutside = high || low ? proximityOutside + 1 : 0;
            if(high || low)
            {
                Put(STATUS, 2, high);
            }
            if(Bit(INT_CFG, 0) && proximityOutside > Bits(0x1A, 0, 4))
            {
                Put(STATUS, 1, true);
            }
        }

        private void Pin()
        {
            if(Bit(INT_CFG, 1))
            {
                Interrupt.Set(!Bit(STATUS, 2));
                return;
            }
            Interrupt.Set(!(Bit(STATUS, 1) && Bit(INT_CFG, 0) || Bit(STATUS, 4) && Bit(INT_CFG, 2)));
        }

        private void Plan()
        {
            var due = Math.Min(lightDue, proximityDue);
            if(due == double.MaxValue)
            {
                StopSampling();
            }
            else
            {
                Single(Math.Max(0, due - Now));
            }
        }

        private int Three(int register) => Registers[register] | Registers[register + 1] << 8 | Registers[register + 2] << 16;

        private double LightPeriod => Math.Max(new[] { 0.4, 0.2, 0.1, 0.05, 0.025, 0.003125, 0.003125, 0.003125 }[Bits(LS_RATE, 4, 3)],
                                               new[] { 0.025, 0.05, 0.1, 0.2, 0.5, 1, 2, 2 }[Bits(LS_RATE, 0, 3)]);

        private double ProximityPeriod => new[] { 0.00625, 0.00625, 0.0125, 0.025, 0.05, 0.1, 0.2, 0.4 }[Bits(PS_RATE, 0, 3)];

        private double lightDue, proximityDue;
        private int lightOutside, proximityOutside, lastLight;

        // lux per count of the data sheet: gain 1, 3, 6, 9, 18 by 20, 19, 18, 17, 16 bits
        private static readonly double[,] LuxPerCount = {
            { 0.136, 0.273, 0.548, 1.099, 2.193 },
            { 0.045, 0.090, 0.180, 0.359, 0.722 },
            { 0.022, 0.045, 0.090, 0.179, 0.360 },
            { 0.015, 0.030, 0.059, 0.119, 0.239 },
            { 0.007, 0.015, 0.029, 0.059, 0.117 },
        };

        private const int CTRL = 0x00, PS_RATE = 0x03, LS_RATE = 0x04, LS_GAIN = 0x05, STATUS = 0x07, INT_CFG = 0x19;
    }
}
