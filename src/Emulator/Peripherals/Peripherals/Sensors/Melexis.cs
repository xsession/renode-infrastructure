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
    /// Melexis MLX90614 infrared thermometer, SMBus 0x5A. A command byte, then a word low byte first and a PEC (CRC-8,
    /// x8+x2+x1+1, over address with W, command, address with R and the data): 00-1F RAM (04/05 raw IR, 06 Ta, 07 To1,
    /// 08 To2; temperatures in 0.02 K), 20-3F EEPROM (00 To max, 01 To min, 02 PWMCTRL, 03 Ta range, 04 emissivity, 05
    /// configuration, 0E SMBus address, 1C-1F ID), F0 flags, FF sleep.
    /// <para>The PEC is computed with the address in EEPROM 0E (the chip knows no other). A write to EEPROM needs a right
    /// PEC and an erased (zero) cell; then the cell is busy for 5 ms. The temperatures are those set, whatever emissivity
    /// and filters are set (the thing has the emissivity the chip assumes); the raw IR words read 0. EEPROM values other
    /// than emissivity (FFFF) and address (5A) are plausible ones, not from the sheet. Sleep ends at the next access (the
    /// chip needs SCL held low). Not modelled: PWM and thermal relay output, filter settling.</para>
    /// </summary>
    [Chip("MLX90614", 0x5A)]
    public class MLX90614 : SensorChip
    {
        public MLX90614(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -70, 380)] public double ObjectTemperature { get; set; } = 25.0;
        [Measures("degC", -40, 125)] public double AmbientTemperature { get; set; } = 25.0;
        /// <summary>Of the second zone, on dual zone parts.</summary>
        public double ObjectTemperature2 { get; set; } = 25.0;

        public override void Write(byte[] data)
        {
            foreach(var b in data)
            {
                message.Add(b);
            }
        }

        public override byte[] Read(int count = 1)
        {
            asleep = false;
            var command = message.Count > 0 ? message[0] : -1;
            message.Clear();
            int value;
            if(command >= 0 && command < 0x20)
            {
                value = Ram(command);
            }
            else if(command >= 0x20 && command < 0x40)
            {
                value = Now < busyUntil ? 0xFFFF : eeprom[command & 0x1F];
            }
            else if(command == 0xF0)
            {
                value = 0x0010 | (Now < busyUntil ? 0x80 : 0);
            }
            else
            {
                value = 0xFFFF;
            }
            var address = eeprom[0x0E] & 0x7F;
            var frame = new[] { (byte)(address << 1), (byte)command, (byte)(address << 1 | 1), (byte)value, (byte)(value >> 8) };
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = i < 2 ? frame[3 + i] : i == 2 ? Crc8(frame, 0x07, 0) : (byte)0xFF;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            if(message.Count >= 2)
            {
                Execute();
                message.Clear();
            }
        }

        protected override void PowerOn()
        {
            message.Clear();
            asleep = false;
            busyUntil = 0;
            var defaults = new Dictionary<int, int> { [0x00] = 0x9993, [0x01] = 0x62E3, [0x02] = 0x0201, [0x03] = 0xF71C, [0x04] = 0xFFFF,
                                                      [0x05] = 0x9FB4, [0x0E] = 0xBE5A, [0x1C] = 0x1234, [0x1D] = 0x5678, [0x1E] = 0x9ABC, [0x1F] = 0xDEF0 };
            Array.Clear(eeprom, 0, eeprom.Length);
            foreach(var pair in defaults)
            {
                eeprom[pair.Key] = pair.Value;
            }
        }

        protected override void Sample()
        {
        }

        private void Execute()
        {
            var command = message[0];
            var address = eeprom[0x0E] & 0x7F;
            var frame = new List<byte> { (byte)(address << 1) };
            frame.AddRange(message.GetRange(0, message.Count - 1));
            var good = Crc8(frame, 0x07, 0) == message[message.Count - 1];
            if(!good)
            {
                return;
            }
            if(command == 0xFF && message.Count == 2)
            {
                asleep = true;
                return;
            }
            if(command < 0x20 || command >= 0x40 || message.Count != 4 || Now < busyUntil)
            {
                return;
            }
            var cell = command & 0x1F;
            var value = message[1] | message[2] << 8;
            if(value != 0 && eeprom[cell] != 0)
            {
                return;                                                 // not erased: what the chip writes then is not defined
            }
            if(cell <= 0x05 || cell == 0x0E || cell == 0x0F || cell == 0x19)
            {
                eeprom[cell] = value;
                busyUntil = Now + 0.005;
            }
        }

        private int Ram(int address)
        {
            double kelvin;
            switch(address)
            {
            case 0x06: kelvin = AmbientTemperature + 273.15; break;
            case 0x07: kelvin = ObjectTemperature + 273.15; break;
            case 0x08: kelvin = ObjectTemperature2 + 273.15; break;
            default: return 0;
            }
            return Clamp(kelvin / 0.02, 0, 0x7FFF);
        }

        private readonly List<byte> message = new List<byte>();
        private readonly int[] eeprom = new int[32];
        private double busyUntil;
        private bool asleep;
    }

    /// <summary>What the Melexis sensors with 16-bit addresses share: a write is the address, high byte first, then words; a read goes on word by word.</summary>
    public abstract class MelexisWordChip : SensorChip
    {
        protected MelexisWordChip(IMachine machine) : base(machine)
        {
        }

        public override void Write(byte[] data)
        {
            Update();
            foreach(var b in data)
            {
                written.Add(b);
                if(written.Count == 2)
                {
                    pointer = written[0] << 8 | written[1];
                    addressed = true;
                    high = true;
                }
                else if(written.Count > 2 && written.Count % 2 == 0)
                {
                    WriteWord(pointer, written[written.Count - 2] << 8 | b);
                    pointer = pointer + 1 & 0xFFFF;
                }
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            if(!addressed)
            {
                pointer = DirectReadStart;
                high = true;
            }
            addressed = true;
            written.Clear();
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                if(high)
                {
                    word = ReadWord(pointer);
                    answer[i] = (byte)(word >> 8);
                }
                else
                {
                    answer[i] = (byte)word;
                    pointer = pointer + 1 & 0xFFFF;
                }
                high = !high;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            written.Clear();
            addressed = false;
        }

        protected abstract int ReadWord(int address);
        protected abstract void WriteWord(int address, int value);
        protected virtual int DirectReadStart => 0;

        private readonly List<byte> written = new List<byte>();
        private int pointer, word;
        private bool addressed, high = true;
    }

    /// <summary>
    /// Melexis MLX90632 infrared thermometer (medical), I2C 0x3A. 16-bit addresses and words: 2405-2407 ID, 240B
    /// EE_VERSION (0105), 240C-2430 calibration (32-bit constants low word first), 2481-2482 Ha and Hb, 24C0-24CF customer
    /// data, 24D4 EE_CONTROL, 24D5 address, 24E1-24E2 measurement settings (refresh 10:8), 3000 address, 3001 REG_CONTROL
    /// (sob 11, soc 3, mode 2:1), 3005 commands (0006 reset, 554C EEPROM unlock), 3FFF REG_STATUS (busy 10, eeprom busy 9,
    /// brown-out 8, cycle position 6:2, new data 0), 4000-4008 RAM.
    /// <para>The calibration is the data sheet's worked example (P_R, P_G, P_O, Ea, Eb, Fa, Fb, Ga, Gb, Ka, Ha, Hb); its
    /// formulas are run backwards: RAM_9 (old ambient) stays 23000, RAM_6 gives <see cref="AmbientTemperature"/>, and the
    /// object words of both positions give <see cref="ObjectTemperature"/> for emissivity 1. Each measurement of the table
    /// (two) takes the refresh time. EE_VERSION and the reset values of REG_CONTROL (continuous, medical) are from
    /// Melexis' library, not the sheet. Not modelled: the extended range table, burst timing beyond two measurements,
    /// the 1.8 us SCL rule of sleeping step mode, the I2C address change.</para>
    /// </summary>
    [Chip("MLX90632", 0x3A)]
    public class MLX90632 : MelexisWordChip
    {
        public MLX90632(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -20, 100)] public double ObjectTemperature { get; set; } = 36.6;
        [Measures("degC", -20, 85)] public double AmbientTemperature { get; set; } = 25.0;

        protected override void PowerOn()
        {
            Array.Clear(eeprom, 0, eeprom.Length);
            Array.Clear(ram, 0, ram.Length);
            void Long(int address, long value)
            {
                eeprom[address - 0x2400] = (int)(value & 0xFFFF);
                eeprom[address - 0x2400 + 1] = (int)(value >> 16 & 0xFFFF);
            }
            eeprom[0x05] = 0x1A2B;
            eeprom[0x06] = 0x3C4D;
            eeprom[0x07] = 0x5E6F;
            eeprom[0x09] = 0x0000;
            eeprom[0x0B] = 0x0105;
            Long(0x240C, 0x005D0103);                                   // P_R
            Long(0x240E, 0x051CFAE5);                                   // P_G
            Long(0x2410, 0);                                            // P_T
            Long(0x2412, 0x00001900);                                   // P_O
            Long(0x2424, 0x0051CFAE);                                   // Ea
            Long(0x2426, 0x005D0103);                                   // Eb
            Long(0x2428, 0x03506351);                                   // Fa
            Long(0x242A, unchecked((int)0xFE2571F1));                   // Fb
            Long(0x242C, unchecked((int)0xFDFFA7A5));                   // Ga
            eeprom[0x2E] = 0x2600;                                      // Gb
            eeprom[0x2F] = 0x2A00;                                      // Ka
            eeprom[0x81] = 0x4000;                                      // Ha
            eeprom[0x82] = 0x0000;                                      // Hb
            eeprom[0xD4] = 0x0006;
            eeprom[0xD5] = 0x001D;
            eeprom[0xE1] = 0x820D;
            eeprom[0xE2] = 0x821D;
            control = 0x0006;
            status = 0;
            unlocked = false;
            busyUntil = 0;
            position = 0;
            Restart();
        }

        protected override int DirectReadStart => 0x3FFF;

        protected override int ReadWord(int address)
        {
            if(address >= 0x2400 && address < 0x2400 + eeprom.Length)
            {
                return Now < busyUntil ? 0xFFFF : eeprom[address - 0x2400];
            }
            if(address >= 0x4000 && address <= 0x403B)
            {
                return ram[address - 0x4000] & 0xFFFF;
            }
            switch(address)
            {
            case 0x3000: return eeprom[0xD5];
            case 0x3001: return control;
            case 0x3FFF:
                var mode = control >> 1 & 3;
                var busy = mode == 3 || Converting && mode != 0;
                return status | (busy ? 0x400 : 0) | (Now < busyUntil ? 0x200 : 0);
            }
            return 0xFFFF;
        }

        protected override void WriteWord(int address, int value)
        {
            if(address == 0x3005)
            {
                if(value == 0x0006)
                {
                    Reset();
                }
                unlocked = value == 0x554C;
                return;
            }
            if(address == 0x3FFF)
            {
                status = status & ~0x101 | value & 0x101;
                return;
            }
            if(address == 0x3001)
            {
                var before = control >> 1 & 3;
                control = value & 0x01F6;
                var mode = control >> 1 & 3;
                if(mode != before || mode != 3 && (value & 0x0808) != 0)
                {
                    steps = mode == 3 ? int.MaxValue : (value & 0x0800) != 0 ? 2 : (value & 0x0008) != 0 ? 1 : 0;
                    Restart();
                }
                return;
            }
            var cell = address - 0x2400;
            var writable = cell >= 0xC0 && cell <= 0xCF || cell == 0x81 || cell == 0x82 || cell == 0xD4 || cell == 0xD5 || cell == 0xE1 || cell == 0xE2;
            if(unlocked && writable && Now >= busyUntil && (control >> 1 & 3) != 3 && (value == 0 || eeprom[cell] == 0))
            {
                eeprom[cell] = value;
                busyUntil = Now + 0.01;
            }
            unlocked = false;
        }

        protected override void Sample()
        {
            position = position % 2 + 1;
            Convert(position);
            status = status & ~0x7D | position << 2 | 1;
            if(steps != int.MaxValue && --steps <= 0)
            {
                StopSampling();
            }
        }

        private void Restart()
        {
            StopSampling();
            var mode = control >> 1 & 3;
            if(mode == 3)
            {
                steps = int.MaxValue;
            }
            if(mode != 0 && steps > 0)
            {
                Continuous(MeasurementTime);
            }
        }

        private void Convert(int at)
        {
            double Signed32(int cell) => (int)((uint)eeprom[cell] | (uint)eeprom[cell + 1] << 16);
            var pR = Signed32(0x0C) / 256;
            var pG = Signed32(0x0E) / 1048576;
            var pO = Signed32(0x12) / 256;
            var ea = Signed32(0x24) / 65536;
            var eb = Signed32(0x26) / 256;
            var fa = Signed32(0x28) / Math.Pow(2, 46);
            var fb = Signed32(0x2A) / Math.Pow(2, 36);
            var ga = Signed32(0x2C) / Math.Pow(2, 36);
            var gb = (short)eeprom[0x2E] / 1024.0;
            var ka = (short)eeprom[0x2F] / 1024.0;
            var ha = (short)eeprom[0x81] / 16384.0;
            var hb = (short)eeprom[0x82] / 1024.0;
            const double old = 23000;
            // P_T is zero in this calibration: Ta = P_O + (AMB - P_R) / P_G
            var amb = pR + (AmbientTemperature - pO) * pG;
            var fresh = 12 * amb * old / (524288 - amb * gb);
            var ambientNew = Math.Max(-32768, Math.Min(32767, Math.Round(fresh)));
            amb = ambientNew / 12 / (old + gb * ambientNew / 12) * 524288;
            var dut = (amb - eb) / ea + 25;
            var to = ObjectTemperature + hb;
            var alpha = fa * ha * (1 + ga * (ObjectTemperature - 25) + fb * (dut - 25));
            var sto = alpha * (Math.Pow(to + 273.15, 4) - Math.Pow(dut + 273.15, 4));
            var s = Math.Max(-32768, Math.Min(32767, Math.Round(sto * (old + ka * ambientNew / 12) * 12 / 524288)));
            ram[3 * at] = ram[3 * at + 1] = (int)s;
            ram[5] = (int)ambientNew;
            ram[8] = (int)old;
        }

        private double MeasurementTime => 2.0 / (1 << (eeprom[0xE1] >> 8 & 7));

        private readonly int[] eeprom = new int[0x100];
        private readonly int[] ram = new int[0x3C];
        private int control, status, position, steps;
        private double busyUntil;
        private bool unlocked;
    }

    /// <summary>
    /// Melexis MLX90640 32x24 thermal array, I2C 0x33. 16-bit addresses and words: EEPROM 2400-273F, RAM 0400-073F
    /// (pixels from 0400 row by row, then 0700 Vbe, 0708/0728 compensation pixel, 070A gain, 0720 PTAT, 072A VDD), 8000
    /// status (subpage 2:0, new data 3, overwrite 4), 800D control 1 (subpage mode 0, data hold 2, repeat 3, subpage 4,
    /// refresh 9:7, resolution 11:10, chess 12), 800E-8010 copied from EEPROM 240C-240F at power-on.
    /// <para>The calibration words 2410-243F are the data sheet's worked example, except TGC, which is 0 as in the BAA parts
    /// (so the compensation pixel does not enter the pixels); 2400-240F other than 240C-240F and the per-pixel words are
    /// made up (small offset, sensitivity and Kta deviations; pixel (12,16) is the example's). The sheet's formulas are run
    /// backwards: VDD gives 3.3 V, PTAT is 1711 and Vbe gives <see cref="AmbientTemperature"/>, gain is the EEPROM gain,
    /// and each pixel of the measured subpage gives its temperature (emissivity 1, the two-step To of Melexis' library)
    /// to within the rounding of one count. Each subpage takes one refresh period; only its pixels change. Not modelled:
    /// step mode (status bit 5), the interleaved mode corrections (interleaved reads as if chess calibrated), EEPROM writes,
    /// noise.</para>
    /// </summary>
    [Chip("MLX90640", 0x33)]
    public class MLX90640 : MelexisWordChip
    {
        public MLX90640(IMachine machine) : base(machine)
        {
            Calibrate();
            Reset();
        }

        [Measures("degC", -40, 300)] public double ObjectTemperature { get; set; } = 25.0;
        [Measures("degC", -40, 85)] public double AmbientTemperature { get; set; } = 25.0;

        /// <summary>Gives one pixel (row 0-23, column 0-31, as read from 0400 on) its own temperature.</summary>
        public void SetPixel(int row, int column, double temperature)
        {
            if(row < 0 || row >= Rows || column < 0 || column >= Columns)
            {
                throw new RecoverableException("row 0-23, column 0-31");
            }
            pixels[row * Columns + column] = temperature;
        }

        /// <summary>Back to <see cref="ObjectTemperature"/> for all pixels.</summary>
        public void ClearPixels()
        {
            for(var i = 0; i < pixels.Length; i++)
            {
                pixels[i] = double.NaN;
            }
        }

        protected override void PowerOn()
        {
            Array.Clear(ram, 0, ram.Length);
            control = eeprom[0x0C];
            control2 = eeprom[0x0D];
            configuration = eeprom[0x0E];
            status = 0;
            next = 0;
            StopSampling();
            Continuous(SubpageTime);
        }

        protected override int DirectReadStart => 0x8000;

        protected override int ReadWord(int address)
        {
            if(address >= 0x2400 && address < 0x2400 + eeprom.Length)
            {
                return eeprom[address - 0x2400];
            }
            if(address >= 0x0400 && address < 0x0400 + ram.Length)
            {
                return ram[address - 0x0400];
            }
            switch(address)
            {
            case 0x8000: return status;
            case 0x800D: return control;
            case 0x800E: return control2;
            case 0x800F: return configuration;
            case 0x8010: return eeprom[0x0F];
            }
            return 0;
        }

        protected override void WriteWord(int address, int value)
        {
            switch(address)
            {
            case 0x8000:
                status = status & ~0x18 | value & 0x18;
                break;
            case 0x800D:
                var before = SubpageTime;
                control = value;
                if(SubpageTime != before)
                {
                    StopSampling();
                    Continuous(SubpageTime);
                }
                break;
            case 0x800E:
                control2 = value;
                break;
            case 0x800F:
                configuration = value;
                break;
            }
        }

        protected override void Sample()
        {
            int subpage;
            if((control & 0x01) == 0)
            {
                subpage = 0;
            }
            else if((control & 0x08) != 0)
            {
                subpage = control >> 4 & 1;
            }
            else
            {
                subpage = next;
                next ^= 1;
            }
            if((control & 0x04) != 0 && (status & 0x10) == 0)
            {
                return;                                                 // data hold without overwrite: RAM stays
            }
            Measure(subpage);
            status = status & ~0x07 | subpage | 0x08;
        }

        private void Measure(int subpage)
        {
            // VDD: the library corrects the reading by 2^(calibrated resolution - set resolution)
            var resolution = control >> 10 & 3;
            var vdd = Math.Round(vdd25 * Math.Pow(2, resolution - resolutionEE));
            ram[0x32A] = (ushort)(short)vdd;
            // Ta, with VDD at 3.3 V: PTAT_art = PTAT_25 + Kt_PTAT (Ta - 25), PTAT fixed, Vbe solved
            const double ptat = 1711;
            var art = vPtat25 + ktPtat * (AmbientTemperature - 25);
            var vbe = Math.Max(-32768, Math.Min(32767, Math.Round(ptat * 262144 / art - ptat * alphaPtat)));
            ram[0x320] = (ushort)ptat;
            ram[0x300] = (ushort)(short)vbe;
            var ta = (ptat / (ptat * alphaPtat + vbe) * 262144 - vPtat25) / ktPtat + 25;
            ram[0x30A] = (ushort)gainEE;
            ram[0x308] = (ushort)(short)Math.Round(offsetCp[0] * (1 + ktaCp * (ta - 25)));
            ram[0x328] = (ushort)(short)Math.Round(offsetCp[1] * (1 + ktaCp * (ta - 25)));
            var chess = (control & 0x1000) != 0;
            for(var p = 0; p < Rows * Columns; p++)
            {
                var row = p / Columns;
                var pattern = chess ? (row ^ p) & 1 : row & 1;
                if(pattern != subpage)
                {
                    continue;
                }
                var target = double.IsNaN(pixels[p]) ? ObjectTemperature : pixels[p];
                var vir = Infrared(alpha[p] * (1 + ksTa * (ta - 25)), ta, target);
                var raw = Math.Round(vir + offset[p] * (1 + kta[p] * (ta - 25)));
                ram[p] = (ushort)(short)Math.Max(-32768, Math.Min(32766, raw));
            }
        }

        // The compensated IR signal that Melexis' calculation turns into the temperature wanted (it rises with it)
        private double Infrared(double alphaCompensated, double ta, double target)
        {
            var taTr = Math.Pow(ta + 273.15, 4);
            double Temperature(double vir)
            {
                var sx = ksTo[1] * Math.Pow(alphaCompensated * alphaCompensated * alphaCompensated * (vir + alphaCompensated * taTr), 0.25);
                var to = Math.Pow(vir / (alphaCompensated * (1 - ksTo[1] * 273.15) + sx) + taTr, 0.25) - 273.15;
                var range = to < ct[1] ? 0 : to < ct[2] ? 1 : to < ct[3] ? 2 : 3;
                return Math.Pow(vir / (alphaCompensated * alphaCorrection[range] * (1 + ksTo[range] * (to - ct[range]))) + taTr, 0.25) - 273.15;
            }
            var low = -0.9 * alphaCompensated * taTr;
            var high = 40000.0;
            for(var i = 0; i < 60; i++)
            {
                var middle = (low + high) / 2;
                var t = Temperature(middle);
                if(double.IsNaN(t) || t < target)
                {
                    low = middle;
                }
                else
                {
                    high = middle;
                }
            }
            return (low + high) / 2;
        }

        private void Calibrate()
        {
            var example = new ushort[]
            {
                0x4210, 0xFFBB, 0x0202, 0xF202, 0xF2F2, 0xE2E2, 0xD1E1, 0xB1D1, 0xF10F, 0xF00F, 0xE0EF, 0xE0EF, 0xE1E1, 0xF3F2, 0xF404, 0xE504,
                0x79A6, 0x2F44, 0xFFDD, 0x2210, 0x3333, 0x2233, 0xEF01, 0x9ACC, 0xEEDC, 0x10FF, 0x2221, 0x3333, 0x2333, 0x0112, 0xEEFF, 0xBBDD,
                0x18EF, 0x2FF1, 0x5952, 0x9D68, 0x5454, 0x0994, 0x6956, 0x5354, 0x2363, 0xE446, 0xFBB5, 0x044B, 0xF000, 0x9797, 0x9797, 0x2889
            };
            Array.Copy(example, 0, eeprom, 0x10, example.Length);
            var header = new ushort[] { 0x00AE, 0x499A, 0x0000, 0x2061, 0x0005, 0x0320, 0x03E0, 0x1A2B, 0x3C4D, 0x5E6F, 0x0000, 0x0000, 0x1901, 0x0000, 0x0000, 0xBE33 };
            Array.Copy(header, eeprom, header.Length);
            for(var p = 0; p < Rows * Columns; p++)
            {
                var word = ((p * 7 % 9 - 4) & 63) << 10 | ((p * 5 % 13 - 6) & 63) << 4 | ((p * 3 % 5 - 2) & 7) << 1;
                eeprom[0x40 + p] = (ushort)(word == 0 ? 0x0010 : word);
            }
            eeprom[0x40 + 11 * Columns + 15] = 0x08A0;                    // pixel (12,16) of the example

            int S(int value, int bits) => (value & (1 << bits) - 1) >= 1 << (bits - 1) ? (value & (1 << bits) - 1) - (1 << bits) : value & (1 << bits) - 1;
            int Nibble(int first, int k) => S(eeprom[first + k / 4] >> 4 * (k % 4), 4);
            int E(int cell) => eeprom[cell];
            vdd25 = ((E(0x33) & 0xFF) - 256) * 32 - 8192;
            ktPtat = S(E(0x32), 10) / 8.0;
            vPtat25 = (short)E(0x31);
            alphaPtat = (E(0x10) >> 12) / 4.0 + 8;
            gainEE = (short)E(0x30);
            resolutionEE = E(0x38) >> 12 & 3;
            ksTa = S(E(0x3C) >> 8, 8) / 8192.0;
            var step = (E(0x3F) >> 12 & 3) * 10;
            ct[0] = -40;
            ct[1] = 0;
            ct[2] = (E(0x3F) >> 4 & 15) * step;
            ct[3] = (E(0x3F) >> 8 & 15) * step + ct[2];
            var ksToScale = Math.Pow(2, (E(0x3F) & 15) + 8);
            ksTo[0] = S(E(0x3D), 8) / ksToScale;
            ksTo[1] = S(E(0x3D) >> 8, 8) / ksToScale;
            ksTo[2] = S(E(0x3E), 8) / ksToScale;
            ksTo[3] = S(E(0x3E) >> 8, 8) / ksToScale;
            alphaCorrection[0] = 1 / (1 + ksTo[0] * 40);
            alphaCorrection[1] = 1;
            alphaCorrection[2] = 1 + ksTo[1] * ct[2];
            alphaCorrection[3] = alphaCorrection[2] * (1 + ksTo[2] * (ct[3] - ct[2]));
            offsetCp[0] = S(E(0x3A), 10);
            offsetCp[1] = offsetCp[0] + S(E(0x3A) >> 10, 6);
            var ktaScale1 = Math.Pow(2, (E(0x38) >> 4 & 15) + 8);
            ktaCp = S(E(0x3B), 8) / ktaScale1;
            var ktaAverage = new[] { S(E(0x36) >> 8, 8), S(E(0x37) >> 8, 8), S(E(0x36), 8), S(E(0x37), 8) };
            for(var p = 0; p < Rows * Columns; p++)
            {
                int row = p / Columns, column = p % Columns, word = E(0x40 + p);
                offset[p] = (short)E(0x11) + (Nibble(0x12, row) << (E(0x10) >> 8 & 15)) + (Nibble(0x18, column) << (E(0x10) >> 4 & 15))
                            + (S(word >> 10, 6) << (E(0x10) & 15));
                alpha[p] = (E(0x21) + (Nibble(0x22, row) << (E(0x20) >> 8 & 15)) + (Nibble(0x28, column) << (E(0x20) >> 4 & 15))
                            + (S(word >> 4, 6) << (E(0x20) & 15))) / Math.Pow(2, (E(0x20) >> 12) + 30);
                kta[p] = (ktaAverage[2 * (row & 1) + (column & 1)] + (S(word >> 1, 3) << (E(0x38) & 15))) / ktaScale1;
            }
            ClearPixels();
        }

        private double SubpageTime => 2.0 / (1 << (control >> 7 & 7));

        private const int Rows = 24;
        private const int Columns = 32;
        private readonly ushort[] eeprom = new ushort[832];
        private readonly ushort[] ram = new ushort[0x340];
        private readonly double[] pixels = new double[Rows * Columns];
        private readonly double[] offset = new double[Rows * Columns];
        private readonly double[] alpha = new double[Rows * Columns];
        private readonly double[] kta = new double[Rows * Columns];
        private readonly double[] ksTo = new double[4];
        private readonly double[] ct = new double[4];
        private readonly double[] alphaCorrection = new double[4];
        private readonly double[] offsetCp = new double[2];
        private double ktPtat, vPtat25, alphaPtat, ksTa, ktaCp;
        private int vdd25, gainEE, resolutionEE;
        private int control, control2, configuration, status, next;
    }
}
