//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Sensors;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// ST STMPE610 4-wire resistive touch screen controller (Adafruit's 2.8 / 3.5 inch TFT shields and the STMPE610
    /// breakout), on I2C (address 0x41 with ADDR0 low, 0x44 with it high: table 6) or SPI. Registers from the data sheet (DocID 15432 Rev 4,
    /// table 11): CHIP_ID 00-01 = 0x0811, ID_VER 02 = 03, SYS_CTRL1 03 (SOFT_RESET bit 1), SYS_CTRL2 04 (clock off bits:
    /// TSC 1, ADC 0; reset 0x0F), SPI_CFG 08 (AUTO_INCR bit 2), INT_CTRL 09 (polarity bit 2, edge bit 1, GLOBAL_INT bit 0),
    /// INT_EN 0A / INT_STA 0B (TOUCH_DET 0, FIFO_TH 1, FIFO_OFLOW 2, FIFO_FULL 3, FIFO_EMPTY 4; writing 1 clears),
    /// ADC_CTRL1 20 (reset 0x9C) / ADC_CTRL2 21 (reset 01), TSC_CTRL 40 (TSC_STA bit 7, TRACK 6:4, OP_MOD 3:1, EN 0),
    /// TSC_CFG 41 (averaging, touch detect delay, settling), FIFO_TH 4A, FIFO_STA 4B (OFLOW 7, FULL 6, EMPTY 5, TH_TRIG 4,
    /// RESET 0), FIFO_SIZE 4C, TSC_DATA_X/Y/Z 4D/4F/51, TSC_FRACTION_Z 56, TSC_DATA 57 (0xD7 without auto-increment),
    /// TSC_I_DRIVE 58.
    /// <list type="bullet">
    /// <item>While the touch screen controller is enabled (EN) with its and the ADC's clocks on and the panel is touched
    /// (<see cref="Touch"/>), a sample goes into the 128-sample FIFO every sampling cycle: touch detect delay x 2 +
    /// settling time x 3 + averaging x ADC conversion time x 3 (X/Y/Z mode; x 2 and x 2 in the X/Y mode), as section 10
    /// gives it. TSC_DATA gives the packed sample of the operating mode (table 16: X/Y/Z = 4 bytes X[11:4], X[3:0]Y[11:8],
    /// Y[7:0], Z).</item>
    /// <item>INT pin (<see cref="SensorChip.Interrupt"/>): asserted while INT_STA and INT_EN share a bit and GLOBAL_INT is
    /// set, high or low by INT_POLARITY.</item>
    /// <item>SPI: the first byte is the address with bit 7 set for a read; the data of a read comes in the third byte, after
    /// the dummy address byte the drivers send (the Linux stmpe-spi driver and Adafruit's library both take the third byte).
    /// </item>
    /// </list>
    /// Chosen here, no source: TSC_STA reads the live touch state (the table's reset value 0x90 has bit 7 set, which would
    /// claim a touch); TOUCH_DET in INT_STA is set when a touch starts and when it ends; X and Y are reported as given
    /// (12-bit) in the 10-bit ADC mode too; Z is the given 8-bit value whatever FRACTION_Z says; window tracking (TRACK) and
    /// the window registers are stored but do not filter samples; an edge-type interrupt is driven as a level.
    /// </summary>
    public class STMPE610 : RegisterChip
    {
        public STMPE610(IMachine machine) : base(machine)
        {
            Reset();
        }

        public bool Touched { get; private set; }

        public int FifoCount => fifo.Count;

        /// <summary>Samples taken into the FIFO since reset.</summary>
        public int SamplesTaken { get; private set; }

        /// <summary>The panel is touched at raw X, Y (0-4095) with pressure Z (0-255).</summary>
        public void Touch(int x, int y, int z = 128)
        {
            Update();
            touchX = Math.Max(0, Math.Min(4095, x));
            touchY = Math.Max(0, Math.Min(4095, y));
            touchZ = Math.Max(0, Math.Min(255, z));
            if(!Touched)
            {
                Touched = true;
                Registers[INT_STA] |= TOUCH_DET;
            }
            Rearm();
        }

        public void Release()
        {
            Update();
            if(Touched)
            {
                Touched = false;
                Registers[INT_STA] |= TOUCH_DET;
            }
            Rearm();
        }

        /// <summary>Seconds a sampling cycle takes with the current settings.</summary>
        public double SamplingCycle
        {
            get
            {
                var cfg = Registers[TSC_CFG];
                var average = 1 << (cfg >> 6);
                var delay = DetectDelay[cfg >> 3 & 7];
                var settle = Settling[cfg & 7];
                var clocks = SampleClocks[Registers[ADC_CTRL1] >> 4 & 7];
                var frequency = AdcFrequency[Registers[ADC_CTRL2] & 3];
                var conversion = average * clocks / frequency;
                var axes = OperatingMode == 0 ? 3 : OperatingMode == 1 ? 2 : 1;
                return delay * 2 + settle * axes + conversion * axes;
            }
        }

        public int OperatingMode => Registers[TSC_CTRL] >> 1 & 7;

        protected override void PowerOn()
        {
            Array.Clear(Registers, 0, Registers.Length);
            Registers[0x00] = 0x08;
            Registers[0x01] = 0x11;
            Registers[0x02] = 0x03;
            Registers[SYS_CTRL2] = 0x0F;
            Registers[SPI_CFG] = 0x01;
            Registers[INT_STA] = FIFO_EMPTY;
            Registers[ADC_CTRL1] = 0x9C;
            Registers[ADC_CTRL2] = 0x01;
            Registers[0x22] = 0xFF;
            Registers[TSC_CTRL] = 0x10;    // TRACK 001 of the reset value 0x90; bit 7 is the live touch state
            Big(0x42, 0x0FFF);
            Big(0x44, 0x0FFF);
            fifo.Clear();
            lastSample = new byte[4];
            SamplesTaken = 0;
            StopSampling();
            UpdateInterrupt();
        }

        public override void Reset()
        {
            Touched = false;
            base.Reset();
        }

        protected override void Sample()
        {
            if(!Running || !Touched)
            {
                StopSampling();
                return;
            }
            var packed = Pack();
            if(fifo.Count >= FifoDepth)
            {
                overflow = true;
                Registers[INT_STA] |= FIFO_OFLOW;
            }
            else
            {
                foreach(var b in packed)
                {
                    fifo.Enqueue(b);
                }
                sampleCount++;
                SamplesTaken++;
                lastSample = packed;
                UpdateDataRegisters();
                if(sampleCount == FifoDepth)
                {
                    Registers[INT_STA] |= FIFO_FULL;
                }
                if(Registers[FIFO_TH] != 0 && sampleCount == Registers[FIFO_TH])
                {
                    Registers[INT_STA] |= FIFO_TH_BIT;
                }
            }
            UpdateInterrupt();
        }

        protected override int Address(byte first) => first;

        protected override int Next(int register) => register == TSC_DATA_NOINC ? register : register + 1 & 0xFF;

        protected override int SpiDummyBytes => 1;

        protected override int SpiNext(int register) => (Registers[SPI_CFG] & 0x04) != 0 ? register + 1 & 0x7F : register;

        protected override byte ReadRegister(int register)
        {
            switch(register)
            {
            case TSC_CTRL:
                return (byte)(Registers[TSC_CTRL] & 0x7F | (Touched && Running ? 0x80 : 0));
            case FIFO_STA:
                return (byte)((overflow ? 0x80 : 0) | (sampleCount >= FifoDepth ? 0x40 : 0) | (fifo.Count == 0 ? 0x20 : 0)
                    | (Registers[FIFO_TH] != 0 && sampleCount >= Registers[FIFO_TH] ? 0x10 : 0) | (Registers[FIFO_STA] & 1));
            case FIFO_SIZE:
                return (byte)sampleCount;
            case TSC_DATA:
            case TSC_DATA_NOINC:
                return Pop();
            default:
                return register < 0x80 ? Registers[register] : (byte)0;
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case SYS_CTRL1:
                if((value & 0x02) != 0)
                {
                    var touched = Touched;
                    PowerOn();
                    Touched = touched;
                    return;
                }
                Registers[SYS_CTRL1] = (byte)(value & 0x01);
                break;
            case INT_STA:
                Registers[INT_STA] &= (byte)~value;
                break;
            case TSC_CTRL:
                var wasOn = (Registers[TSC_CTRL] & 1) != 0;
                // OP_MOD cannot be written while EN = 1
                var keep = wasOn ? Registers[TSC_CTRL] & 0x0E : value & 0x0E;
                Registers[TSC_CTRL] = (byte)(value & 0x71 | keep);
                if(!wasOn && (value & 1) != 0)
                {
                    ClearFifo();    // the FIFO resets when the controller is enabled
                }
                break;
            case FIFO_STA:
                Registers[FIFO_STA] = (byte)(value & 1);
                if((value & 1) != 0)
                {
                    ClearFifo();
                }
                break;
            case 0x00:
            case 0x01:
            case 0x02:
            case FIFO_SIZE:
            case TSC_DATA:
            case TSC_DATA_NOINC:
                break;
            default:
                if(register < 0x80)
                {
                    Registers[register] = value;
                }
                break;
            }
            Rearm();
            UpdateInterrupt();
        }

        private bool Running => (Registers[TSC_CTRL] & 1) != 0 && (Registers[SYS_CTRL2] & 0x03) == 0 && (Registers[FIFO_STA] & 1) == 0
            && (Registers[SYS_CTRL1] & 1) == 0;

        private void Rearm()
        {
            if(Running && Touched)
            {
                var cycle = SamplingCycle;
                if(!Converting || Math.Abs(Period - cycle) > 1e-12)
                {
                    Continuous(cycle);
                }
            }
            else
            {
                StopSampling();
            }
            UpdateInterrupt();
        }

        private byte[] Pack()
        {
            switch(OperatingMode)
            {
            case 0:
                return new[] { (byte)(touchX >> 4), (byte)((touchX & 0xF) << 4 | touchY >> 8), (byte)touchY, (byte)touchZ };
            case 1:
                return new[] { (byte)(touchX >> 4), (byte)((touchX & 0xF) << 4 | touchY >> 8), (byte)touchY };
            case 2:
                return new[] { (byte)(touchX >> 4), (byte)((touchX & 0xF) << 4) };
            case 3:
                return new[] { (byte)(touchY >> 4), (byte)((touchY & 0xF) << 4) };
            default:
                return new[] { (byte)touchZ };
            }
        }

        private int SampleBytes => OperatingMode == 0 ? 4 : OperatingMode == 1 ? 3 : OperatingMode == 4 ? 1 : 2;

        private byte Pop()
        {
            if(fifo.Count == 0)
            {
                return 0;
            }
            var b = fifo.Dequeue();
            if(fifo.Count % SampleBytes == 0)
            {
                sampleCount = fifo.Count / SampleBytes;
                if(sampleCount < FifoDepth)
                {
                    overflow = false;
                }
                if(fifo.Count == 0)
                {
                    Registers[INT_STA] |= FIFO_EMPTY;
                }
                UpdateInterrupt();
            }
            return b;
        }

        private void ClearFifo()
        {
            fifo.Clear();
            sampleCount = 0;
            overflow = false;
            Registers[INT_STA] |= FIFO_EMPTY;
        }

        private void UpdateDataRegisters()
        {
            Big(0x4D, touchX);
            Big(0x4F, touchY);
            Registers[0x51] = (byte)touchZ;
            for(var i = 0; i < 4; i++)
            {
                Registers[0x52 + i] = i < lastSample.Length ? lastSample[i] : (byte)0;
            }
        }

        private void UpdateInterrupt()
        {
            var active = (Registers[INT_CTRL] & 1) != 0 && (Registers[INT_STA] & Registers[INT_EN]) != 0;
            var high = (Registers[INT_CTRL] & 0x04) != 0;
            Interrupt.Set(active == high);
        }

        private readonly Queue<byte> fifo = new Queue<byte>();
        private byte[] lastSample = new byte[4];
        private int sampleCount, touchX, touchY, touchZ;
        private bool overflow;

        private const int FifoDepth = 128;
        private const int SYS_CTRL1 = 0x03, SYS_CTRL2 = 0x04, SPI_CFG = 0x08, INT_CTRL = 0x09, INT_EN = 0x0A, INT_STA = 0x0B;
        private const int ADC_CTRL1 = 0x20, ADC_CTRL2 = 0x21, TSC_CTRL = 0x40, TSC_CFG = 0x41, FIFO_TH = 0x4A, FIFO_STA = 0x4B;
        private const int FIFO_SIZE = 0x4C, TSC_DATA = 0x57, TSC_DATA_NOINC = 0xD7;
        private const byte TOUCH_DET = 0x01, FIFO_TH_BIT = 0x02, FIFO_OFLOW = 0x04, FIFO_FULL = 0x08, FIFO_EMPTY = 0x10;
        private static readonly double[] DetectDelay = { 10e-6, 50e-6, 100e-6, 500e-6, 1e-3, 5e-3, 10e-3, 50e-3 };
        private static readonly double[] Settling = { 10e-6, 100e-6, 500e-6, 1e-3, 5e-3, 10e-3, 50e-3, 100e-3 };
        private static readonly double[] SampleClocks = { 36, 44, 56, 64, 80, 96, 124, 124 };
        private static readonly double[] AdcFrequency = { 1.625e6, 3.25e6, 6.5e6, 6.5e6 };
    }
}
