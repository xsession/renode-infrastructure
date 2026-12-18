//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Sensirion SPS30 particulate matter sensor, I2C 0x69 (SEL pin to GND; left open the module speaks UART with SHDLC
    /// frames, which this model does not do): mass concentration PM1.0, PM2.5, PM4.0, PM10 (µg/m³), number concentration
    /// PM0.5..PM10 (#/cm³) and the typical particle size (µm).
    /// <list type="bullet">
    /// <item>16-bit commands, words with CRC-8 (0x31 from 0xFF). 0x0010 with the word 0x0300 (big-endian IEEE754 floats) or
    /// 0x0500 (16-bit integers) measures once a second, 0x0104 stops. 0x0202 answers 0x0001 when there are new values,
    /// 0x0300 reads them (10 values: 20 words as floats, 10 as integers) and clears that flag. Before the first measurement
    /// all values read 0; without new ones the last ones come again.</item>
    /// <item>0x1001 sleeps (only when not measuring); asleep, the chip ignores everything but 0x1103, which wakes it.
    /// 0x5607 cleans the fan (while measuring), 0x8004 reads or writes the cleaning interval (2 words, seconds; 604800 at
    /// power-on), 0xD002 product type, 0xD033 serial number, 0xD100 firmware version, 0xD206 status (2 words), 0xD210 clears
    /// it, 0xD304 resets.</item>
    /// </list>
    /// As integers the typical size is in nm. Answers are ready at once (the maker's Arduino library reads them without a
    /// wait). Not stated in the sources at hand, so chosen: the product type "00080000", the firmware version 2.2, the serial
    /// number. Not modelled: the 10 s of a fan cleaning (the values go on), the warm-up of the readings, the status bits
    /// (always 0), the UART interface.
    /// </summary>
    [Chip("SPS30", 0x69)]
    public class SPS30 : SensirionNode
    {
        public SPS30(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("ug/m3", 0, 1000)] public double PM1 { get; set; } = 4;
        [Measures("ug/m3", 0, 1000)] public double PM25 { get; set; } = 6;
        [Measures("ug/m3", 0, 1000)] public double PM4 { get; set; } = 7;
        [Measures("ug/m3", 0, 1000)] public double PM10 { get; set; } = 8;
        [Measures("#/cm3", 0, 3000)] public double Particles05 { get; set; } = 25;
        [Measures("#/cm3", 0, 3000)] public double Particles1 { get; set; } = 30;
        [Measures("#/cm3", 0, 3000)] public double Particles25 { get; set; } = 31;
        [Measures("#/cm3", 0, 3000)] public double Particles4 { get; set; } = 32;
        [Measures("#/cm3", 0, 3000)] public double Particles10 { get; set; } = 32;
        [Measures("um", 0.3, 10)] public double TypicalSize { get; set; } = 0.5;

        protected override void PowerOn()
        {
            base.PowerOn();
            measuring = asleep = false;
            integers = false;
            values = new double[10];
        }

        protected override void Command(int command, byte[] arguments)
        {
            if(asleep)
            {
                if(command == 0x1103)
                {
                    asleep = false;
                }
                Silence();
                return;
            }
            switch(command)
            {
            case 0x0010:
                var words = Words(arguments);
                if(measuring || words == null || words.Length != 1 || (words[0] != 0x0300 && words[0] != 0x0500))
                {
                    Unknown(command);
                    break;
                }
                Silence();
                integers = words[0] == 0x0500;
                measuring = true;
                Continuous(1);
                break;
            case 0x0104:
                Silence();
                StopSampling();
                Taken();
                measuring = false;
                break;
            case 0x0202:
                AnswerWords(0, Fresh ? 1 : 0);
                break;
            case 0x0300 when measuring:
                AnswerWords(0, Encoded());
                Taken();
                break;
            case 0x1001 when !measuring:
                Silence();
                asleep = true;
                break;
            case 0x1103:
                Silence();
                break;
            case 0x5607 when measuring:
                Silence();
                break;
            case 0x8004:
                Setting(command, arguments, 0, 604800 >> 16, 604800 & 0xFFFF);
                break;
            case 0xD002:
                AnswerText(0, "00080000", 8);
                break;
            case 0xD033:
                AnswerText(0, "6F2A5C1E3B4D7A90", 32);
                break;
            case 0xD100:
                AnswerWords(0, 0x0202);
                break;
            case 0xD206:
                AnswerWords(0, 0, 0);
                break;
            case 0xD210:
                Silence();
                break;
            case 0xD304:
                Reset();
                break;
            default:
                Unknown(command);
                break;
            }
        }

        protected override void Sample()
        {
            base.Sample();
            values = new[] { PM1, PM25, PM4, PM10, Particles05, Particles1, Particles25, Particles4, Particles10, TypicalSize };
        }

        private int[] Encoded()
        {
            var words = new List<int>();
            for(var i = 0; i < values.Length; i++)
            {
                if(integers)
                {
                    words.Add(Unsigned(i == 9 ? values[i] * 1000 : values[i], 16));
                    continue;
                }
                var bits = BitConverter.SingleToInt32Bits((float)values[i]);
                words.Add(bits >> 16 & 0xFFFF);
                words.Add(bits & 0xFFFF);
            }
            return words.ToArray();
        }

        private bool measuring, asleep, integers;
        private double[] values;
    }
}
