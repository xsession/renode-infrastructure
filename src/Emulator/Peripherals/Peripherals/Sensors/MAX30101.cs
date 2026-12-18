//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Maxim (Analog Devices) MAX30101 pulse oximeter and heart-rate sensor (red, IR and green LEDs), I2C 0x57. Register map from
    /// the SparkFun MAX3010x library, Linux max30102.c and Zephyr max30101 (the data sheet did not load):
    /// <list type="bullet">
    /// <item>00 INT_STATUS1 (A_FULL 7, PPG_RDY 6, ALC_OVF 5, PWR_RDY 0), 01 INT_STATUS2 (DIE_TEMP_RDY 1), 02/03 enables, 04
    /// FIFO_WR_PTR, 05 OVF_COUNTER, 06 FIFO_RD_PTR (5 bits each), 07 FIFO_DATA, 08 FIFO_CONFIG (SMP_AVE 7..5, ROLLOVER_EN 4,
    /// FIFO_A_FULL 3..0), 09 MODE_CONFIG (SHDN 7, RESET 6 clears itself, MODE 2..0: 2 red, 3 red+IR, 7 multi-LED), 0A
    /// SPO2_CONFIG (ADC_RGE 6..5, SR 4..2: 50-3200 Hz, LED_PW 1..0), 0C-0F LED amplitudes, 10 pilot, 11-12 slots (1 red, 2 IR,
    /// 3 green), 1F TINT (signed °C), 20 TFRAC (3..0, 1/16 °C), 21 TEMP_CONFIG (TEMP_EN 0), FF PART_ID 0x15.</item>
    /// <item>The FIFO holds 32 samples; a sample is 3 bytes per active LED, high byte first, 18 bits left-justified: with pulse
    /// width 69/118/215/411 µs the lowest 3/2/1/0 bits are 0 (Zephyr shifts right by 3 - LED_PW). A read of 07 does not move
    /// the register address. Without ROLLOVER_EN a full FIFO keeps its samples and counts the lost ones in OVF_COUNTER.</item>
    /// <item>INT (<see cref="SensorChip.Interrupt"/>, active low) while an enabled flag is set; reading a status register clears
    /// its flags.</item>
    /// </list>
    /// The LED channels are given in counts of the 18-bit scale (the ADC range and LED current do not scale them: the optical
    /// path is not modelled). Not found in the sources opened: REV_ID (0 here), how PWR_RDY clears (by reading 00 here), the
    /// temperature conversion time (29 ms here) and the FIFO depth beyond SparkFun's wrap at 32. Proximity mode is only storage.
    /// The parts MAX30102 and MAX30105 share PART_ID 0x15 and are not told apart by any register in these sources.
    /// </summary>
    [Chip("MAX30101", 0x57)]
    public class MAX30101 : RegisterChip
    {
        public MAX30101(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("counts", 0, 262143)] public double Red { get; set; } = 100000;
        [Measures("counts", 0, 262143)] public double Infrared { get; set; } = 120000;
        [Measures("counts", 0, 262143)] public double Green { get; set; } = 50000;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 30;

        protected override bool InterruptUsed => (Registers[0x02] & 0xE0) != 0 || (Registers[0x03] & 0x02) != 0;

        protected override void PowerOn()
        {
            fifo.Clear();
            averaged = 0;
            sums = new double[3];
            Registers[0x00] = 0x01;
            Registers[0xFF] = 0x15;
            ShowPin();
        }

        protected override int Next(int register) => register == FifoData ? register : register + 1 & 0xFF;

        protected override byte ReadRegister(int register)
        {
            switch(register)
            {
            case 0x00:
            case 0x01:
                var value = Registers[register];
                Registers[register] = 0;
                ShowPin();
                return value;
            case FifoData:
                if(current.Count == 0 && fifo.Count > 0)
                {
                    current = new Queue<byte>(fifo.Dequeue());
                    Registers[ReadPointer] = (byte)(Registers[ReadPointer] + 1 & 0x1F);
                }
                return current.Count > 0 ? current.Dequeue() : (byte)0;
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case 0x00:
            case 0x01:
            case FifoData:
            case 0x1F:
            case 0x20:
            case 0xFE:
            case 0xFF:
                return;
            case WritePointer:
            case 0x05:
            case ReadPointer:
                Registers[register] = (byte)(value & 0x1F);
                Rebuild();
                return;
            case Mode:
                if((value & 0x40) != 0)
                {
                    StopSampling();
                    Reset();
                    Registers[0x00] = 0;
                    return;
                }
                Registers[Mode] = (byte)(value & 0x87);
                SetRate();
                return;
            case SpO2:
                Registers[SpO2] = (byte)(value & 0x7F);
                SetRate();
                return;
            case 0x08:
            case 0x11:
            case 0x12:
                Registers[register] = value;                            // slots too: they decide which LEDs a sample has
                SetRate();
                return;
            case 0x21:
                Registers[0x21] = (byte)(value & 1);
                if((value & 1) != 0)
                {
                    temperatureDue = Now + TemperatureTime;
                    if(Period == 0)
                    {
                        Single(TemperatureTime);
                    }
                }
                return;
            }
            Registers[register] = value;
            ShowPin();
        }

        protected override void Sample()
        {
            if(temperatureDue > 0 && Now >= temperatureDue)
            {
                temperatureDue = 0;
                var sixteenths = (int)System.Math.Floor(Temperature * 16);
                Registers[0x1F] = (byte)(sbyte)System.Math.Max(-128, System.Math.Min(127, sixteenths >> 4));
                Registers[0x20] = (byte)(sixteenths & 0x0F);
                Registers[0x21] = 0;
                Registers[0x01] |= 0x02;
                ShowPin();
            }
            var leds = Leds;
            if(Bit(Mode, 7) || leds.Count == 0 || Period == 0)
            {
                return;
            }
            var values = new[] { Red, Infrared, Green };
            for(var i = 0; i < 3; i++)
            {
                sums[i] += values[i];
            }
            if(++averaged < 1 << System.Math.Min(5, Bits(0x08, 5, 3)))
            {
                return;
            }
            var unused = 3 - Bits(SpO2, 0, 2);
            var sample = new List<byte>();
            foreach(var led in leds)
            {
                var raw = Unsigned(sums[led] / averaged, 18) >> unused << unused;
                sample.Add((byte)(raw >> 16));
                sample.Add((byte)(raw >> 8));
                sample.Add((byte)raw);
            }
            averaged = 0;
            sums = new double[3];
            if(fifo.Count >= 32)
            {
                if(!Bit(0x08, 4))
                {
                    Registers[0x05] = (byte)System.Math.Min(0x1F, Registers[0x05] + 1);
                    return;
                }
                fifo.Dequeue();
                Registers[ReadPointer] = (byte)(Registers[ReadPointer] + 1 & 0x1F);
                Registers[0x05] = (byte)System.Math.Min(0x1F, Registers[0x05] + 1);
            }
            fifo.Enqueue(sample.ToArray());
            Registers[WritePointer] = (byte)(Registers[WritePointer] + 1 & 0x1F);
            Registers[0x00] |= 0x40;
            if(fifo.Count >= 32 - Bits(0x08, 0, 4))
            {
                Registers[0x00] |= 0x80;
            }
            ShowPin();
        }

        /// <summary>The LEDs of a sample in slot order: 0 red, 1 IR, 2 green.</summary>
        private List<int> Leds
        {
            get
            {
                var list = new List<int>();
                switch(Bits(Mode, 0, 3))
                {
                case 2:
                    list.Add(0);
                    break;
                case 3:
                    list.Add(0);
                    list.Add(1);
                    break;
                case 7:
                    foreach(var slot in new[] { Bits(0x11, 0, 3), Bits(0x11, 4, 3), Bits(0x12, 0, 3), Bits(0x12, 4, 3) })
                    {
                        if(slot >= 1 && slot <= 3)
                        {
                            list.Add(slot - 1);
                        }
                    }
                    break;
                }
                return list;
            }
        }

        /// <summary>The pointers were written: the FIFO keeps as many samples as lie between them (their contents stay).</summary>
        private void Rebuild()
        {
            var count = Registers[WritePointer] - Registers[ReadPointer] & 0x1F;
            while(fifo.Count > count)
            {
                fifo.Dequeue();
            }
            current.Clear();
        }

        private void SetRate()
        {
            averaged = 0;
            sums = new double[3];
            if(Bit(Mode, 7) || Leds.Count == 0)
            {
                if(temperatureDue > 0)
                {
                    Single(System.Math.Max(1e-6, temperatureDue - Now));
                }
                else
                {
                    StopSampling();
                }
                return;
            }
            Continuous(1.0 / new[] { 50, 100, 200, 400, 800, 1000, 1600, 3200 }[Bits(SpO2, 2, 3)]);
        }

        private void ShowPin()
        {
            var active = (Registers[0x00] & Registers[0x02] & 0xE0) != 0 || (Registers[0x01] & Registers[0x03] & 0x02) != 0;
            Interrupt.Set(!active);
        }

        private readonly Queue<byte[]> fifo = new Queue<byte[]>();
        private Queue<byte> current = new Queue<byte>();
        private double[] sums = new double[3];
        private int averaged;
        private double temperatureDue;

        private const int WritePointer = 0x04;
        private const int ReadPointer = 0x06;
        private const int FifoData = 0x07;
        private const int Mode = 0x09;
        private const int SpO2 = 0x0A;
        private const double TemperatureTime = 0.029;
    }
}
