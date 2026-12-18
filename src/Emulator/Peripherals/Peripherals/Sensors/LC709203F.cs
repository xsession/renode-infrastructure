//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// onsemi LC709203F fuel gauge for one Li-ion cell, I2C 0x0B (data sheet LC709203F/D; Adafruit LC709203F library). 16-bit
    /// registers, low byte first, each word followed by a CRC-8 (polynomial 0x07, start 0) over the whole frame: for a write
    /// 0x16, command, low, high; for a read 0x16, command, 0x17, low, high. A write with a wrong CRC is ignored.
    /// <list type="bullet">
    /// <item>06 thermistor B (0x0D34), 07 initial RSOC (0xAA55 starts it again), 08 cell temperature in 0.1 K (0x0BA6; written by
    /// the host in I2C mode, from <see cref="Temperature"/> in thermistor mode), 09 cell voltage mV, 0A current direction,
    /// 0B APA (adjustment pack application), 0C APT (0x001E), 0D RSOC %, 0F ITE 0.1 %, 11 IC version, 12 change of the
    /// parameter, 13 alarm low RSOC (8), 14 alarm low cell voltage (0), 15 IC power mode (1 operational, 2 sleep), 16 status
    /// bit (0 I2C, 1 thermistor), 1A number of the parameter (0x0301).</item>
    /// <item>ALARMB (<see cref="SensorChip.Interrupt"/>, open drain, low) while RSOC is at or below 13 or the voltage at or below 14,
    /// when they are not 0.</item>
    /// </list>
    /// The gauge's own estimate is not modelled: RSOC is <see cref="Charge"/> rounded and ITE is <see cref="Charge"/> in 0.1 %.
    /// The IC version (11) was not found in the sources opened; it reads <see cref="IcVersion"/> (0 by default). Values written
    /// to 06, 0B, 0C, 12 are kept as storage.
    /// </summary>
    [Chip("LC709203F", 0x0B)]
    public class LC709203F : SensorChip
    {
        public LC709203F(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("V", 2.5, 4.5)] public double Voltage { get; set; } = 3.8;
        [Measures("%", 0, 100)] public double Charge { get; set; } = 60;
        [Measures("degC", -20, 60)] public double Temperature { get; set; } = 25;

        public int IcVersion { get; set; }

        public bool Asleep => words[0x15] == 2;

        public override void Write(byte[] data)
        {
            readIndex = 0;
            foreach(var b in data)
            {
                written[count++ % written.Length] = b;
            }
            if(count >= 1)
            {
                command = written[0];
            }
            if(count == 4)
            {
                var crc = Crc8(new byte[] { 0x16, written[0], written[1], written[2] }, 0x07, 0);
                if(crc != written[3])
                {
                    this.Log(LogLevel.Warning, "Write of 0x{0:X2} with a wrong CRC", written[0]);
                    return;
                }
                Store(written[0], written[1] | written[2] << 8);
            }
        }

        public override byte[] Read(int count = 1)
        {
            var value = Load(command);
            var frame = new byte[] { (byte)value, (byte)(value >> 8), Crc8(new byte[] { 0x16, (byte)command, 0x17, (byte)value, (byte)(value >> 8) }, 0x07, 0) };
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = readIndex < 3 ? frame[readIndex] : (byte)0xFF;
                readIndex++;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            count = 0;
            readIndex = 0;
        }

        protected override void PowerOn()
        {
            Array.Clear(words, 0, words.Length);
            words[0x06] = 0x0D34;
            words[0x08] = 0x0BA6;
            words[0x0A] = 0;
            words[0x0C] = 0x001E;
            words[0x13] = 8;
            words[0x14] = 0;
            words[0x15] = 1;
            words[0x16] = 0;
            words[0x1A] = 0x0301;
            count = 0;
            command = 0;
            Pin();
        }

        protected override void Sample()
        {
        }

        private int Load(int register)
        {
            switch(register)
            {
            case 0x08:
                return words[0x16] == 1 ? Unsigned((Temperature + 273.15) * 10, 16) : words[0x08];
            case 0x09:
                return Unsigned(Voltage * 1000, 16);
            case 0x0D:
                Pin();
                return Unsigned(Math.Round(Charge), 16);
            case 0x0F:
                return Unsigned(Charge * 10, 16);
            case 0x11:
                return IcVersion & 0xFFFF;
            default:
                return register < words.Length ? words[register] : 0;
            }
        }

        private void Store(int register, int value)
        {
            switch(register)
            {
            case 0x06: case 0x08: case 0x0A: case 0x0B: case 0x0C: case 0x12: case 0x13: case 0x14: case 0x16:
                words[register] = value;
                break;
            case 0x15:
                if(value == 1 || value == 2)
                {
                    words[register] = value;
                }
                break;
            case 0x07:
                break;
            default:
                this.Log(LogLevel.Warning, "Write of 0x{0:X4} to read-only or unknown 0x{1:X2}", value, register);
                break;
            }
            Pin();
        }

        private void Pin()
        {
            var low = words[0x13] != 0 && Math.Round(Charge) <= words[0x13]
                || words[0x14] != 0 && Voltage * 1000 <= words[0x14];
            Interrupt.Set(!low);
        }

        private readonly int[] words = new int[0x20];
        private readonly byte[] written = new byte[8];
        private int count, command, readIndex;
    }
}
