//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Maxim MAX30102 pulse oximeter / heart-rate sensor (I2C 0x57; <c>max30105: true</c> for the 3-LED MAX30105,
    /// part ID 0x15 for both). Interrupt status 00-01 (PPG_RDY, DIE_TEMP_RDY), enables 02-03, FIFO write pointer
    /// 04, overflow counter 05, read pointer 06, FIFO data 07 (3 bytes per active LED per sample, 18 bits),
    /// FIFO configuration 08 (sample averaging, rollover), mode 09 (SHDN, RESET self-clears; 2 heart rate: red,
    /// 3 SpO2: red + IR, 7 multi-LED with slots 11-12), SpO2 configuration 0A (ADC range, sample rate, pulse
    /// width), LED amplitudes 0C-10, die temperature 1F-21 (TEMP_EN self-clears after 29 ms), revision FE, part
    /// ID FF. Samples enter the 32-deep FIFO at the sample rate divided by the averaging; their values follow
    /// <see cref="Red"/> and <see cref="IR"/> with a pulsatile component at <see cref="HeartRate"/> beats/min
    /// (<see cref="Perfusion"/> = AC/DC ratio) while <see cref="Finger"/> is on the sensor.
    /// </summary>
    public class MAX30102 : II2CPeripheral
    {
        public MAX30102(IMachine machine, bool max30105 = false)
        {
            this.machine = machine;
            this.max30105 = max30105;
            Reset();
        }

        public bool Finger { get; set; } = true;
        public double Red { get; set; } = 90000;
        public double IR { get; set; } = 110000;
        public double Green { get; set; } = 20000;
        public double HeartRate { get; set; } = 72;
        public double Perfusion { get; set; } = 0.01;
        public double Temperature { get; set; } = 30.5;

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x00] = 0x01;  // PWR_RDY
            regs[0xFE] = 0x03;
            regs[0xFF] = 0x15;
            wr = rd = 0;
            count = 0;
            pointer = 0;
            fifoByte = 0;
            lastSampleTime = PartTime.Now(machine);
            tempReadyAt = -1;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(pointer, data[i]);
                if(pointer != 0x07)
                {
                    pointer++;
                }
            }
        }

        public byte[] Read(int n = 1)
        {
            var r = new byte[n];
            for(var i = 0; i < n; i++)
            {
                r[i] = ReadRegister(pointer);
                if(pointer != 0x07)
                {
                    pointer++;
                }
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private int ActiveLeds
        {
            get
            {
                switch(regs[0x09] & 7)
                {
                case 2: return 1;
                case 3: return 2;
                case 7:
                {
                    var n = 0;
                    for(var s = 0; s < 4; s++)
                    {
                        var slot = (s < 2 ? regs[0x11] >> (4 * s) : regs[0x12] >> (4 * (s - 2))) & 7;
                        if(slot != 0)
                        {
                            n = s + 1;
                        }
                    }
                    return Math.Max(1, n);
                }
                default: return 0;
                }
            }
        }

        private double SampleRate
        {
            get
            {
                var rates = new[] { 50.0, 100, 200, 400, 800, 1000, 1600, 3200 };
                var avg = 1 << Math.Min(5, (regs[0x08] >> 5) & 7);
                return rates[(regs[0x0A] >> 2) & 7] / avg;
            }
        }

        private void Fill()
        {
            var now = PartTime.Now(machine);
            if((regs[0x09] & 0x80) != 0 || ActiveLeds == 0)
            {
                lastSampleTime = now;
                return;
            }
            var period = 1 / SampleRate;
            while(now - lastSampleTime >= period)
            {
                lastSampleTime += period;
                if(count == 32)
                {
                    if((regs[0x08] & 0x10) == 0)
                    {
                        regs[0x05] = (byte)Math.Min(31, regs[0x05] + 1);
                        continue;   // FIFO full, no rollover: the sample is lost
                    }
                    rd = (rd + 1) % 32;
                    count--;
                    regs[0x05] = (byte)Math.Min(31, regs[0x05] + 1);
                }
                StoreSample(wr, lastSampleTime);
                wr = (wr + 1) % 32;
                count++;
                regs[0x00] |= 0x40;     // PPG_RDY
            }
            if(count > 32 - (regs[0x08] & 0x0F))
            {
                regs[0x00] |= 0x80;     // A_FULL
            }
        }

        private void StoreSample(int slot, double t)
        {
            var pulse = 1 + Perfusion * Math.Sin(2 * Math.PI * HeartRate / 60 * t);
            var leds = new[] { Red, IR, Green, 0 };
            for(var l = 0; l < 4; l++)
            {
                var v = Finger ? leds[l] * pulse : 200 + 50 * l;
                fifo[slot, l] = (uint)Math.Max(0, Math.Min(0x3FFFF, Math.Round(v)));
            }
        }

        private byte ReadRegister(byte reg)
        {
            switch(reg)
            {
            case 0x00:
            {
                Fill();
                var v = regs[0x00];
                regs[0x00] = 0;
                return v;
            }
            case 0x01:
            {
                if(tempReadyAt >= 0 && PartTime.Now(machine) >= tempReadyAt)
                {
                    tempReadyAt = -1;
                    regs[0x21] = 0;
                    var t = (int)Math.Floor(Temperature);
                    regs[0x1F] = (byte)(sbyte)t;
                    regs[0x20] = (byte)Math.Round((Temperature - t) / 0.0625);
                    regs[0x01] |= 0x02;
                }
                var v = regs[0x01];
                regs[0x01] = 0;
                return v;
            }
            case 0x04: Fill(); return (byte)wr;
            case 0x06: Fill(); return (byte)rd;
            case 0x07: return FifoByte();
            case 0x09: return regs[0x09];
            default: return regs[reg];
            }
        }

        private byte FifoByte()
        {
            if(count == 0)
            {
                return 0;
            }
            var leds = Math.Max(1, ActiveLeds);
            var led = fifoByte / 3;
            var b = fifoByte % 3;
            var slotMap = new[] { 0, 1, 2, 3 };
            if((regs[0x09] & 7) == 7)
            {
                var s = (led < 2 ? regs[0x11] >> (4 * led) : regs[0x12] >> (4 * (led - 2))) & 7;
                slotMap[led] = Math.Max(0, Math.Min(3, s - 1));
            }
            var v = fifo[rd, slotMap[led]];
            var value = (byte)(b == 0 ? (v >> 16) & 0x03 : b == 1 ? v >> 8 : v);
            fifoByte++;
            if(fifoByte >= 3 * leds)
            {
                fifoByte = 0;
                rd = (rd + 1) % 32;
                count--;
            }
            return value;
        }

        private void WriteRegister(byte reg, byte value)
        {
            switch(reg)
            {
            case 0x04: wr = value & 31; count = (wr - rd + 32) % 32; regs[0x05] = 0; fifoByte = 0; break;
            case 0x05: regs[0x05] = (byte)(value & 31); break;
            case 0x06: rd = value & 31; count = (wr - rd + 32) % 32; fifoByte = 0; break;
            case 0x09:
                if((value & 0x40) != 0)
                {
                    Reset();
                    return;
                }
                regs[0x09] = (byte)(value & 0x87);
                lastSampleTime = PartTime.Now(machine);
                break;
            case 0x21:
                if((value & 1) != 0)
                {
                    regs[0x21] = 1;
                    tempReadyAt = PartTime.Now(machine) + 0.029;
                }
                break;
            case 0x00: case 0x01: case 0x07: case 0xFE: case 0xFF:
                break;
            default:
                regs[reg] = value;
                break;
            }
        }

        private readonly IMachine machine;
        private readonly bool max30105;
        private readonly byte[] regs = new byte[256];
        private readonly uint[,] fifo = new uint[32, 4];
        private int wr, rd, count, fifoByte;
        private byte pointer;
        private double lastSampleTime, tempReadyAt;
    }
}
