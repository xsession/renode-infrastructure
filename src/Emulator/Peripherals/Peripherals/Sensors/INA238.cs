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
    /// TI INA238 power monitor: shunt voltage (±163.84 mV in 5 µV, or ±40.96 mV in 1.25 µV with ADCRANGE), bus voltage (0 to
    /// 85 V in 3.125 mV), die temperature (125 m°C), and current and power that it computes with SHUNT_CAL; I2C 0x40 to 0x4F
    /// by A0 and A1. Current is set and turned into a shunt voltage through <c>shunt</c> (Ω; 0.015 as Adafruit's breakout,
    /// whose example sets that).
    /// <list type="bullet">
    /// <item>Registers behind a pointer, high byte first, 16 bits except POWER (24): 00 CONFIG (RST 15, CONVDLY 13..6,
    /// ADCRANGE 4), 01 ADC_CONFIG (reset 0xFB68: MODE 15..12, VBUSCT 11..9, VSHCT 8..6, VTCT 5..3 of 50 µs..4.12 ms, AVG 2..0
    /// of 1..1024), 02 SHUNT_CAL (0x1000, 15 bits), 04 VSHUNT, 05 VBUS, 06 DIETEMP (15..4), 07 CURRENT, 08 POWER, 0B DIAG_ALRT
    /// (0x0001), 0C SOVL 0x7FFF, 0D SUVL 0x8000, 0E BOVL 0x7FFF, 0F BUVL 0, 10 TEMP_LIMIT 0x7FFF, 11 PWR_LIMIT 0xFFFF, 3E
    /// manufacturer 0x5449, 3F device 0x2381 (die 0x238, revision 1).</item>
    /// <item>CURRENT = VSHUNT in volts × 819.2·10⁶ / SHUNT_CAL (×4 with ADCRANGE): with SHUNT_CAL = 819.2·10⁶ × CURRENT_LSB ×
    /// R (×4) it is the current in CURRENT_LSB. POWER = |CURRENT| × VBUS / 0.2, in 0.2 × CURRENT_LSB × 1 V steps.</item>
    /// <item>Modes 9..F convert continuously, 1..7 once when ADC_CONFIG is written, 0 and 8 shut down. A cycle is the
    /// conversion time of each enabled quantity times the averages; then the values are latched and CNVRF (bit 1) set.</item>
    /// <item>DIAG_ALRT: ALATCH 15, CNVR 14, SLOWALERT 13, APOL 12 are written; MATHOF 9, TMPOL 7, SHNTOL 6, SHNTUL 5, BUSOL 4,
    /// BUSUL 3, POL 2, CNVRF 1, MEMSTAT 0 (always 1) are read. Reading or writing DIAG_ALRT or a new triggered conversion
    /// clears CNVRF. The limit flags follow each conversion, or stay until DIAG_ALRT is read with ALATCH.
    /// <see cref="SensorChip.Interrupt"/> is the ALERT pin: active low (high with APOL) for a limit flag, or for CNVRF with
    /// CNVR.</item>
    /// </list>
    /// Not modelled: CONVDLY, SLOWALERT (all values are the averaged ones here), the shunt temperature compensation. The data
    /// sheet clears CNVRF on a read of DIAG_ALRT only with ALATCH; here a read clears it in either setting, as libraries poll
    /// it that way. Register 03 reads 0.
    /// </summary>
    [Chip("INA238", 0x40)]
    public class INA238 : SensorChip
    {
        public INA238(IMachine machine, double shunt = 0.015) : base(machine)
        {
            Shunt = shunt;
            Reset();
        }

        [Measures("V", 0, 85)] public double BusVoltage { get; set; } = 12;
        [Measures("A", -10, 10)] public double Current { get; set; } = 0.5;
        [Measures("degC", -40, 125)] public double Temperature { get; set; } = 25;

        public double Shunt { get; set; }

        protected override bool InterruptUsed => true;

        public override void Write(byte[] data)
        {
            Update();
            foreach(var value in data)
            {
                if(!addressed)
                {
                    addressed = true;
                    pointer = value;
                    written = 0;
                    readIndex = 0;
                    continue;
                }
                incoming = incoming << 8 | value;
                if(++written == 2)
                {
                    WriteRegister(pointer, incoming & 0xFFFF);
                    written = 0;
                    incoming = 0;
                }
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            addressed = false;
            var size = pointer == Power ? 3 : 2;
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                if(readIndex == 0)
                {
                    word = ReadRegister(pointer);
                }
                answer[i] = (byte)(word >> 8 * (size - 1 - readIndex));
                readIndex = (readIndex + 1) % size;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            addressed = false;
            written = 0;
            incoming = 0;
            readIndex = 0;
        }

        protected override void PowerOn()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[AdcConfig] = 0xFB68;
            registers[ShuntCal] = 0x1000;
            registers[Diag] = MemStat;
            registers[0x0C] = 0x7FFF;
            registers[0x0D] = 0x8000;
            registers[0x0E] = 0x7FFF;
            registers[0x0F] = 0x0000;
            registers[0x10] = 0x7FFF;
            registers[0x11] = 0xFFFF;
            registers[0x3E] = 0x5449;
            registers[0x3F] = 0x2381;
            pointer = 0;
            FinishTransmission();
            Start();
            ShowPin();
        }

        protected override void Sample()
        {
            var mode = registers[AdcConfig] >> 12 & 7;
            var narrow = (registers[ConfigRegister] & 0x10) != 0;
            if((mode & 1) != 0)
            {
                registers[VBus] = Unsigned(BusVoltage / 3.125e-3, 15);
            }
            if((mode & 2) != 0)
            {
                registers[VShunt] = Signed(Current * Shunt / (narrow ? 1.25e-6 : 5e-6), 16);
            }
            if((mode & 4) != 0)
            {
                registers[DieTemp] = Signed(Temperature / 0.125, 12) << 4 & 0xFFFF;
            }
            var flags = 0;
            var calibration = registers[ShuntCal] & 0x7FFF;
            var shunt = (short)registers[VShunt];
            double current = 0;
            if(calibration != 0)
            {
                current = shunt * (narrow ? 1.25e-6 : 5e-6) * 819.2e6 * (narrow ? 4 : 1) / calibration;
            }
            if(current > short.MaxValue || current < short.MinValue)
            {
                flags |= 0x200;                                     // MATHOF
            }
            registers[CurrentRegister] = Signed(current, 16);
            var power = Math.Abs((double)(short)registers[CurrentRegister]) * registers[VBus] * 3.125e-3 / 0.2;
            registers[Power] = Unsigned(power, 24);
            if(shunt > (short)registers[0x0C]) flags |= 0x40;
            if(shunt < (short)registers[0x0D]) flags |= 0x20;
            if(registers[VBus] > (registers[0x0E] & 0x7FFF)) flags |= 0x10;
            if(registers[VBus] < (registers[0x0F] & 0x7FFF)) flags |= 0x08;
            if((short)registers[DieTemp] >> 4 > (short)registers[0x10] >> 4) flags |= 0x80;
            if(registers[Power] >> 8 > registers[0x11]) flags |= 0x04;
            var latched = (registers[Diag] & 0x8000) != 0;
            var kept = latched ? registers[Diag] & LimitFlags : 0;
            registers[Diag] = registers[Diag] & 0xF000 | kept | flags | ConversionReady | MemStat;
            ShowPin();
        }

        private int ReadRegister(int register)
        {
            if(register >= registers.Length)
            {
                return 0;
            }
            var value = registers[register];
            if(register == Diag)
            {
                registers[Diag] &= ~ConversionReady;
                if((registers[Diag] & 0x8000) != 0)
                {
                    registers[Diag] &= ~LimitFlags;
                }
                ShowPin();
            }
            return value;
        }

        private void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case ConfigRegister:
                if((value & 0x8000) != 0)
                {
                    Reset();
                    return;
                }
                registers[ConfigRegister] = value & 0x3FD0;
                break;
            case AdcConfig:
                registers[AdcConfig] = value;
                registers[Diag] &= ~ConversionReady;
                Start();
                ShowPin();
                break;
            case ShuntCal:
                registers[ShuntCal] = value & 0x7FFF;
                break;
            case Diag:
                registers[Diag] = (registers[Diag] & 0x0FFF | value & 0xF000) & ~ConversionReady;
                ShowPin();
                break;
            case 0x0C: case 0x0D: case 0x0E: case 0x0F: case 0x10: case 0x11:
                registers[register] = register == 0x0E || register == 0x0F ? value & 0x7FFF : register == 0x10 ? value & 0xFFF0 : value;
                break;
            default:
                this.Log(LogLevel.Debug, "Write to read-only register 0x{0:X2} ignored", register);
                break;
            }
        }

        private void Start()
        {
            var config = registers[AdcConfig];
            var mode = config >> 12 & 0xF;
            if((mode & 7) == 0)
            {
                StopSampling();
                return;
            }
            var time = ((mode & 1) != 0 ? Times[config >> 9 & 7] : 0) + ((mode & 2) != 0 ? Times[config >> 6 & 7] : 0)
                + ((mode & 4) != 0 ? Times[config >> 3 & 7] : 0);
            time *= Averages[config & 7];
            if((mode & 8) != 0)
            {
                Continuous(time);
            }
            else
            {
                Single(time);
            }
        }

        private void ShowPin()
        {
            var diag = registers[Diag];
            var active = (diag & LimitFlags & ~0x200) != 0 || (diag & 0x4000) != 0 && (diag & ConversionReady) != 0;
            Interrupt.Set(active == ((diag & 0x1000) != 0));
        }

        private readonly int[] registers = new int[0x40];
        private int pointer, written, incoming, readIndex, word;
        private bool addressed;

        private const int ConfigRegister = 0x00;
        private const int AdcConfig = 0x01;
        private const int ShuntCal = 0x02;
        private const int VShunt = 0x04;
        private const int VBus = 0x05;
        private const int DieTemp = 0x06;
        private const int CurrentRegister = 0x07;
        private const int Power = 0x08;
        private const int Diag = 0x0B;
        private const int ConversionReady = 0x0002;
        private const int MemStat = 0x0001;
        private const int LimitFlags = 0x02FC;

        private static readonly double[] Times = { 50e-6, 84e-6, 150e-6, 280e-6, 540e-6, 1052e-6, 2074e-6, 4120e-6 };
        private static readonly int[] Averages = { 1, 4, 16, 64, 128, 256, 512, 1024 };
    }
}
