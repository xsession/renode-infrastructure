//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// The I2C interface of ams' AS726x and AS7265x spectral sensors, I2C 0x49 (AS7263 data sheet v1-00, AS7265x DS000612,
    /// SparkFun AS726X and AS7265x libraries): physical registers 00 STATUS (TX_VALID 1, RX_VALID 0), 01 WRITE, 02 READ.
    /// Writing a virtual address to WRITE asks for that register (its answer comes in READ, RX_VALID set until READ is read);
    /// an address with bit 7 set is followed by a second WRITE byte, the value. The firmware here answers at once, so TX_VALID
    /// always reads 0.
    /// <para>Virtual registers common to the parts: 04 control (RST 7, INT 6, GAIN 5..4 1/3.7/16/64x, BANK 3..2, DATA_RDY 1,
    /// AS7265x: FRST 0), 05 integration time (× 2.8 ms, reset 0xFF), 06 temperature (°C), 07 LED control. Raw values (08-13)
    /// are high byte first; calibrated values (14-2B) are IEEE-754 floats, high byte first. Bank modes 0 and 1 give data
    /// after one integration time, modes 2 and 3 after two; mode 3 is one-shot. INT (<see cref="SensorChip.Interrupt"/>,
    /// active low) with INT=1 when data is ready, released by reading the control register; DATA_RDY is cleared by reading
    /// a raw value.</para>
    /// <para>Counts: the AS7263's 35 counts per µW/cm² at 16x and 166 ms scaled by gain and time; the calibrated value is
    /// the count divided by that factor again (a real part applies its factory calibration). Not modelled: the second
    /// after a reset, the UART with AT commands, firmware updates; the firmware version reads 0.</para>
    /// </summary>
    public abstract class AmsVirtualSpectral : RegisterChip
    {
        protected AmsVirtualSpectral(IMachine machine) : base(machine)
        {
        }

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25.0;

        protected override bool InterruptUsed => (Control & 0x40) != 0;

        protected override void PowerOn()
        {
            Control = 0x08;                                                     // BANK mode 2 after reset (AS7263 sheet)
            IntegrationTime = 0xFF;
            pending = -1;
            answered = false;
            Interrupt.Set(true);
            Start();
        }

        protected override int Next(int register) => register;

        protected override byte ReadRegister(int register)
        {
            switch(register)
            {
            case 0:
                return (byte)(answered ? 1 : 0);
            case 2:
                answered = false;
                return answer;
            default:
                return 0;
            }
        }

        protected override void WriteRegister(int register, byte value)
        {
            if(register != 1)
            {
                return;
            }
            if(pending >= 0)
            {
                var target = pending;
                pending = -1;
                WriteVirtual(target, value);
                return;
            }
            if((value & 0x80) != 0)
            {
                pending = value & 0x7F;
                return;
            }
            answer = ReadVirtual(value);
            answered = true;
        }

        protected override void Sample()
        {
            var scale = 35.0 * new[] { 1, 3.7, 16, 64 }[Control >> 4 & 3] / 16 * Math.Max(1, (int)IntegrationTime) * 2.8 / 166;
            Convert(Control >> 2 & 3, scale);
            Control = (byte)(Control & 0xFE | 0x02);
            Pin();
        }

        /// <summary>A virtual register read; the base answers 04, 05 and 06.</summary>
        protected virtual byte ReadVirtual(int register)
        {
            switch(register)
            {
            case 0x04:
                var value = Control;
                Interrupt.Set(true);
                return value;
            case 0x05:
                return IntegrationTime;
            case 0x06:
                return (byte)(sbyte)Clamp(Temperature, -128, 127);
            default:
                return 0;
            }
        }

        protected virtual void WriteVirtual(int register, byte value)
        {
            switch(register)
            {
            case 0x04:
                if((value & 0x80) != 0)
                {
                    StopSampling();
                    Reset();
                    return;
                }
                Control = (byte)(value & 0x7D | Control & 0x02 & value);   // DATA_RDY can be written to 0
                Start();
                Pin();
                break;
            case 0x05:
                IntegrationTime = value;
                Start();
                break;
            }
        }

        /// <summary>A conversion in bank mode <paramref name="bank"/> is done: put raw and calibrated values in place.</summary>
        protected abstract void Convert(int bank, double scale);

        /// <summary>Raw (08 + 2i) and calibrated (14 + 4i) values of channel i into <paramref name="target"/>.</summary>
        protected static void Store(byte[] target, int i, double light, double scale)
        {
            var count = Clamp(light * scale, 0, 65535);
            target[0x08 + 2 * i] = (byte)(count >> 8);
            target[0x09 + 2 * i] = (byte)count;
            var calibrated = BitConverter.SingleToInt32Bits(scale > 0 ? (float)(count / scale) : 0);
            for(var k = 0; k < 4; k++)
            {
                target[0x14 + 4 * i + k] = (byte)(calibrated >> 24 - 8 * k);
            }
        }

        protected static void Clear(byte[] target, int i)
        {
            for(var k = 0; k < 2; k++)
            {
                target[0x08 + 2 * i + k] = 0;
            }
            for(var k = 0; k < 4; k++)
            {
                target[0x14 + 4 * i + k] = 0;
            }
        }

        protected byte Control;
        protected byte IntegrationTime;

        private void Start()
        {
            var bank = Control >> 2 & 3;
            var time = Math.Max(1, (int)IntegrationTime) * 0.0028 * (bank >= 2 ? 2 : 1);
            if(bank == 3)
            {
                Single(time);
            }
            else
            {
                Continuous(time);
            }
        }

        private void Pin()
        {
            Interrupt.Set((Control & 0x42) != 0x42);
        }

        private int pending;
        private byte answer;
        private bool answered;
    }
}
