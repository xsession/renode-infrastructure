//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Awinic AW9523B 16-bit I2C GPIO expander and 16-channel constant-current LED driver (I2C 1011 0 AD1 AD0:
    /// 0x58-0x5B, the address is the registration; <c>ad0</c>/<c>ad1</c> give the pin straps, which also set the
    /// power-on outputs). From the AW9523B data sheet (July 2019 V1.5) and Adafruit_AW9523 (pin to DIM register map):
    /// <list type="bullet">
    /// <item>Registers: 00/01 Input P0/P1 (pin levels, read only), 02/03 Output (POR by table 1 of the data sheet:
    /// AD1 AD0 = 00 all 0; 01: P1_3-0 and P0_3-0 high (P0 Hi-Z); 10: P1_7-4 and P0_7-4 high; 11 all high),
    /// 04/05 Config (0 = output, 1 = input, POR 00 = all outputs), 06/07 Int enable (0 = enabled, POR 00),
    /// 10 ID = 0x23 (read only), 11 GCR (bit 4 GPOMD: P0 0 = open drain (POR), 1 = push-pull; bits 1:0 ISEL: LED
    /// full scale IMAX, 3/4, 2/4, 1/4 IMAX; IMAX = 37 mA typical), 12/13 LED mode switch (0 = LED mode, 1 = GPIO,
    /// POR FF), 20-2F DIM0-15 (256-step LED current; DIM0-3 = P1_0-3, DIM4-11 = P0_0-7, DIM12-15 = P1_4-7),
    /// 7F soft reset (write 00: every register to its default).</item>
    /// <item>"After sending data to one register, the next data byte is sent to the other register": the pointer
    /// toggles within a pair (00/01 ... 06/07, 12/13); elsewhere it is assumed to increment (no source says).</item>
    /// <item>P1 is always push-pull. LED mode: the pin is a current sink of DIM/256 x the ISEL full scale (assumed: no
    /// source gives the exact code-to-current rule beyond "0~IMAX divided by 256 steps"); the pin level is low while
    /// it sinks (DIM &gt; 0), released otherwise.</item>
    /// <item>Interrupt: an input pin (Config 1) with its Int bit 0 that changes level (either edge) makes INTN (open
    /// drain, active low) active; reading that port's Input register clears it ("P0 port state change must clear
    /// interrupt by read GPIO_INPUT_A register").</item>
    /// </list>
    /// Pins: <see cref="ExpanderPins"/> GPIOs 0-7 = P0_0-7, 8-15 = P1_0-7 (Adafruit's numbering), output 16 = INTN.
    /// Not modelled: the 8 us input deglitch, RSTN pin timing (GPIO input 32 = RSTN, low = reset), the logarithmic look
    /// of the current steps; DIM registers read back their value (the data sheet marks them write-only).
    /// </summary>
    public class AW9523 : ExpanderPins, II2CPeripheral
    {
        public AW9523(IMachine machine, bool ad0 = false, bool ad1 = false, double imax = 0.037) : base(machine, 16, 1)
        {
            this.ad0 = ad0;
            this.ad1 = ad1;
            Imax = imax;
            Reset();
        }

        public const byte ChipId = 0x23;

        /// <summary>LED full-scale current IMAX in amperes (37 mA typical).</summary>
        public double Imax { get; set; }

        public GPIO INTN => Extra(0);

        public bool InterruptActive => pending[0] || pending[1];

        public int Interrupts { get; private set; }

        /// <summary>The current pin <paramref name="pin"/> sinks in LED mode (amperes), 0 in GPIO mode.</summary>
        public double LedCurrent(int pin)
        {
            if(pin < 0 || pin > 15 || !IsLed(pin))
            {
                return 0;
            }
            return Imax * (4 - (gcr & 3)) / 4.0 * Dim(pin) / 256.0;
        }

        /// <summary>The DIM code (0-255) of pin <paramref name="pin"/>.</summary>
        public int Dim(int pin) => pin >= 0 && pin < 16 ? regs[DimRegister(pin)] : 0;

        public int RegisterValue(int address) => address >= 0 && address < 0x80 ? Get(address) : -1;

        public override void Reset()
        {
            Defaults();
            pointer = 0;
            Interrupts = 0;
            ResetPins();
            UpdateInterrupt();
        }

        public override void OnGPIO(int number, bool value)
        {
            if(number == 32)
            {
                if(!value)
                {
                    SoftReset();
                }
                return;
            }
            base.OnGPIO(number, value);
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
                Set(pointer, data[i]);
                pointer = Next(pointer);
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = (byte)Get(pointer);
                if(pointer <= 1)
                {
                    pending[pointer] = false;
                }
                pointer = Next(pointer);
            }
            UpdateInterrupt();
            return r;
        }

        public void FinishTransmission()
        {
        }

        protected override int Drive(int pin)
        {
            var port = pin >> 3;
            var bit = 1 << (pin & 7);
            if(IsLed(pin))
            {
                return Dim(pin) > 0 ? -1 : 0;
            }
            if((regs[0x04 + port] & bit) != 0)
            {
                return 0;
            }
            var high = (regs[0x02 + port] & bit) != 0;
            if(port == 0 && (gcr & 0x10) == 0)
            {
                return high ? 0 : -1;   // P0 open drain
            }
            return high ? 1 : -1;
        }

        // an LED-mode pin whose current sink is off: the LED from VDD holds the node high (assumed, a released pin)
        protected override int Pull(int pin) => IsLed(pin) ? 1 : 0;

        protected override void OnPinsChanged(int changed)
        {
            for(var port = 0; port < 2; port++)
            {
                var c = (changed >> (8 * port)) & 0xFF;
                var watched = regs[0x04 + port] & ~regs[0x06 + port] & regs[0x12 + port] & 0xFF;
                if((c & watched) != 0)
                {
                    pending[port] = true;
                }
            }
            UpdateInterrupt();
        }

        private bool IsLed(int pin) => (regs[0x12 + (pin >> 3)] & (1 << (pin & 7))) == 0;

        private static int DimRegister(int pin)
        {
            return pin < 8 ? 0x24 + pin : pin < 12 ? 0x20 + pin - 8 : 0x2C + pin - 12;
        }

        private int Next(int p)
        {
            if(p <= 0x07 || p == 0x12 || p == 0x13)
            {
                return p ^ 1;
            }
            return (p + 1) & 0x7F;
        }

        private int Get(int a)
        {
            switch(a)
            {
            case 0x00: return Levels & 0xFF;
            case 0x01: return (Levels >> 8) & 0xFF;
            case 0x10: return ChipId;
            case 0x11: return gcr;
            case 0x7F: return 0;
            default: return regs[a & 0x7F];
            }
        }

        private void Set(int a, byte v)
        {
            switch(a)
            {
            case 0x00: case 0x01: case 0x10:
                return;     // read only
            case 0x11:
                gcr = (byte)(v & 0x13);
                if((v & 0xEC) != 0)
                {
                    this.Log(LogLevel.Warning, "GCR test bits written (0x{0:X2}): the data sheet says they must be 0", v);
                }
                break;
            case 0x7F:
                if(v == 0x00)
                {
                    SoftReset();
                }
                return;
            default:
                if(a < 0x80)
                {
                    regs[a] = v;
                }
                break;
            }
            UpdatePins();
        }

        private void SoftReset()
        {
            Defaults();
            UpdatePins();
            UpdateInterrupt();
        }

        private void Defaults()
        {
            Array.Clear(regs, 0, regs.Length);
            var o = (ad1 ? 0xF0 : 0) | (ad0 ? 0x0F : 0);
            regs[0x02] = (byte)o;
            regs[0x03] = (byte)o;
            regs[0x12] = 0xFF;
            regs[0x13] = 0xFF;
            gcr = 0;
            pending[0] = pending[1] = false;
        }

        private void UpdateInterrupt()
        {
            var active = InterruptActive;
            if(active && !lastInterrupt)
            {
                Interrupts++;
            }
            lastInterrupt = active;
            INTN.Set(!active);
        }

        private readonly bool ad0, ad1;
        private readonly byte[] regs = new byte[0x80];
        private readonly bool[] pending = new bool[2];
        private byte gcr;
        private int pointer;
        private bool lastInterrupt;
    }
}
