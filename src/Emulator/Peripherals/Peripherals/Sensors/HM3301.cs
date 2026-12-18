//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Seeed Grove HM3301 laser dust sensor (Hynetek HM-3301), I2C 0x40: PM1.0, PM2.5 and PM10 in µg/m³.
    /// <list type="bullet">
    /// <item>The byte 0x88 selects the I2C interface. A read gives a frame of 29 bytes: 14 words, high byte first, then the
    /// low byte of the sum of the 28 bytes before. Word 0 is reserved, 1 the sensor number, 2..4 PM1.0, PM2.5, PM10 with CF=1
    /// (standard particles), 5..7 the same in the atmosphere, 8..13 not used here (0).</item>
    /// <item>One measurement a second (the module's resolution, "1 s / 0.1 L").</item>
    /// </list>
    /// The atmospheric values are <see cref="PM1"/>, <see cref="PM25"/>, <see cref="PM10"/>; the CF=1 ones follow them unless
    /// <see cref="PM1Standard"/> and its sisters are set (≥ 0). Not in the sources at hand, so chosen: words 0, 1 and 8..13
    /// read 0 (Seeed's example output shows zeros there), the frame is sent with or without 0x88 first, a read after the 29th
    /// byte starts the frame again. The warm-up of about 30 s is not modelled.
    /// </summary>
    [Chip("HM3301", 0x40)]
    public class HM3301 : SensorChip
    {
        public HM3301(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("ug/m3", 0, 1000)] public double PM1 { get; set; } = 8;
        [Measures("ug/m3", 0, 1000)] public double PM25 { get; set; } = 12;
        [Measures("ug/m3", 0, 1000)] public double PM10 { get; set; } = 15;

        public double PM1Standard { get; set; } = -1;
        public double PM25Standard { get; set; } = -1;
        public double PM10Standard { get; set; } = -1;

        public override void Write(byte[] data)
        {
            Update();
            foreach(var value in data)
            {
                if(value != SelectI2C)
                {
                    this.Log(LogLevel.Warning, "Unknown command 0x{0:X2}", value);
                }
            }
            position = 0;
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = frame[position];
                position = (position + 1) % frame.Length;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            position = 0;
        }

        protected override void PowerOn()
        {
            frame = new byte[29];
            position = 0;
            Continuous(1);
        }

        protected override void Sample()
        {
            var words = new int[14];
            words[2] = Unsigned(PM1Standard >= 0 ? PM1Standard : PM1, 16);
            words[3] = Unsigned(PM25Standard >= 0 ? PM25Standard : PM25, 16);
            words[4] = Unsigned(PM10Standard >= 0 ? PM10Standard : PM10, 16);
            words[5] = Unsigned(PM1, 16);
            words[6] = Unsigned(PM25, 16);
            words[7] = Unsigned(PM10, 16);
            var sum = 0;
            for(var i = 0; i < 14; i++)
            {
                frame[2 * i] = (byte)(words[i] >> 8);
                frame[2 * i + 1] = (byte)words[i];
                sum += frame[2 * i] + frame[2 * i + 1];
            }
            frame[28] = (byte)sum;
        }

        private byte[] frame;
        private int position;

        private const byte SelectI2C = 0x88;
    }
}
