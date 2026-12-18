//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Aosong AHT10 humidity (0 to 100 %) and temperature (-40 to 85 °C) sensor, I2C 0x38 (0x39 with ADR to VCC).
    /// <list type="bullet">
    /// <item>E1 08 00 initialises: bit 3 of the second byte turns the calibration on, bits 6..5 pick the mode (normal,
    /// cycle, command). AC 33 00 measures; BA resets (20 ms).</item>
    /// <item>A read gives the status (bit 7 busy, 6..5 mode, 3 calibration on), then 20 bits of humidity
    /// (RH = n / 2^20 × 100 %) and 20 bits of temperature (T = n / 2^20 × 200 - 50 °C): 6 bytes, no CRC, unlike the AHT20.
    /// </item>
    /// </list>
    /// The measurement takes 75 ms here; the AHTxx library waits 80 ms. The calibration bit reads 1 after power-on (the
    /// coefficients are in the chip; the data sheet only asks to check it and to send E1 when it is 0); E1 with bit 3 clear
    /// turns it off. The cycle mode is only shown in the status, it does not measure on its own. Bytes after the sixth read
    /// 0xFF (not stated in the data sheet).
    /// </summary>
    [Chip("AHT10", 0x38)]
    public class AHT10 : SensorChip
    {
        public AHT10(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 50;

        public override void Write(byte[] data)
        {
            written.AddRange(data);
        }

        public override byte[] Read(int count = 1)
        {
            Execute();
            Update();
            var frame = new byte[6];
            frame[0] = (byte)((Converting ? 0x80 : 0) | mode | (calibrated ? 0x08 : 0));
            result.CopyTo(frame, 1);
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = position < frame.Length ? frame[position++] : (byte)0xFF;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            Execute();
            position = 0;
        }

        protected override void PowerOn()
        {
            written.Clear();
            result = new byte[5];
            position = 0;
            mode = 0;
            calibrated = true;
        }

        protected override void Sample()
        {
            var humidity = Unsigned(Humidity / 100 * (1 << 20), 20);
            var temperature = Unsigned((Temperature + 50) / 200 * (1 << 20), 20);
            result = new[] { (byte)(humidity >> 12), (byte)(humidity >> 4), (byte)(humidity << 4 | temperature >> 16), (byte)(temperature >> 8), (byte)temperature };
        }

        private void Execute()
        {
            if(written.Count == 0)
            {
                return;
            }
            var command = written.ToArray();
            written.Clear();
            position = 0;
            Update();
            switch(command[0])
            {
            case 0xAC:
                Single(MeasurementTime);
                break;
            case 0xE1:
                if(command.Length >= 2)
                {
                    mode = command[1] & 0x60;
                    calibrated = (command[1] & 0x08) != 0;
                }
                break;
            case 0xBA:
                Reset();
                break;
            case 0x71:                                          // the AHT20's status command: the status comes first anyway
                break;
            default:
                this.Log(LogLevel.Warning, "Unknown command 0x{0:X2}", command[0]);
                break;
            }
        }

        private readonly List<byte> written = new List<byte>();
        private byte[] result;
        private int position, mode;
        private bool calibrated;

        private const double MeasurementTime = 0.075;
    }
}
