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
    /// Semtech SX1509 16-channel GPIO expander with LED driver and keypad engine (I2C 0x3E, 0x3F, 0x70, 0x71 by ADDR1/0;
    /// the address is the registration). The register map (0x00-0x7F) is taken from SparkFun's SX1509 Arduino library
    /// (sx1509_registers.h) and the Linux pinctrl-sx150x driver; the semantics from the same drivers (the Semtech data
    /// sheet itself could not be opened while writing this model - see "assumed" below):
    /// <list type="bullet">
    /// <item>Pairs of registers: the B register (lower address) holds pins 15-8, the A register (next address) pins
    /// 7-0. InputDisable 00/01, LongSlew 02/03, LowDrive 04/05, PullUp 06/07, PullDown 08/09, OpenDrain 0A/0B,
    /// Polarity 0C/0D, Dir 0E/0F (1 = input), Data 10/11, InterruptMask 12/13 (0 = enabled, POR 0xFF - SparkFun's
    /// begin() checks that 0x13, 0x14 read FF 00), Sense 14-17 (2 bits a pin, pin n at bits 2n of the big-endian
    /// 32-bit 14..17: 01 rising, 10 falling, 11 both), InterruptSource 18/19 and EventStatus 1A/1B (write 1 to clear),
    /// LevelShifter 1C/1D, Clock 1E, Misc 1F, LEDDriverEnable 20/21, debounce 22-24, keypad 25-28, LED timing
    /// 29-68 (TOn, IOn, Off per pin; TRise, TFall for pins 4-7 and 12-15), HighInput 69/6A, Reset 7D (0x12 then 0x34
    /// = software reset), test 7E/7F.</item>
    /// <item>The address pointer increments after every data byte (SparkFun reads and writes 16-bit words as two
    /// bytes from the B register).</item>
    /// <item>Pins: Dir 1 = input (with PullUp / PullDown), Data reads the pin levels of input pins (inverted where
    /// Polarity is set) and the latch of output pins; output pins drive Data, OpenDrain makes a 1 released.</item>
    /// <item>Interrupts: an input pin whose mask bit is 0 and whose sense edge occurs sets its InterruptSource and
    /// EventStatus bits; NINT (open drain, active low) is active while any InterruptSource bit is set.</item>
    /// <item>LED driver (LEDDriverEnable bit set, output pin): <see cref="Intensity"/> is RegIOn while the Data bit is
    /// 0 (SparkFun's ledDriverInit clears it, analogWrite writes IOn), 0 while it is 1.</item>
    /// </list>
    /// Assumed (no source available here): power-on Dir = FF, Data = FF, other registers 0 except InterruptMask;
    /// RegMisc bit 0 = 0 makes a read of RegData clear that bank's InterruptSource (the Linux driver calls bit 0
    /// "AUTOCLEAR_OFF" and sets it); an LED-driver pin is low while its intensity is above 0 (current sink) and high
    /// (released when open drain) otherwise - the PWM waveform, blink/breathe timing (TOn/Off/TRise/TFall), the
    /// logarithmic mode, the keypad engine (KeyData reads FFFF = no key), debounce and the level shifter are stored
    /// but not modelled; the oscillator and OSCIO pin are not modelled.
    /// GPIOs: <see cref="ExpanderPins"/> 0-15, output 16 = NINT; GPIO input 32 = NRESET (low resets).
    /// </summary>
    public class SX1509 : ExpanderPins, II2CPeripheral
    {
        public SX1509(IMachine machine) : base(machine, 16, 1)
        {
            Reset();
        }

        public GPIO NINT => Extra(0);

        public bool InterruptActive => Word(0x18) != 0;

        public int Interrupts { get; private set; }

        /// <summary>The LED driver's ON intensity of pin <paramref name="pin"/> (0-255), 0 when the driver is off.</summary>
        public int Intensity(int pin)
        {
            if(pin < 0 || pin > 15 || !LedEnabled(pin) || IsInput(pin) || Bit(0x10, pin))
            {
                return 0;
            }
            return regs[IonAddress[pin]];
        }

        /// <summary>True when the pin's LED driver has blink timing set (TOn and Off not 0): not animated by the model.</summary>
        public bool Blinking(int pin) => pin >= 0 && pin < 16 && LedEnabled(pin) && regs[IonAddress[pin] - 1] != 0;

        public int RegisterValue(int address) => address >= 0 && address < 0x80 ? Get(address) : -1;

        public int Resets { get; private set; }

        public override void Reset()
        {
            Defaults();
            pointer = 0;
            Interrupts = 0;
            Resets = 0;
            ResetPins();
            UpdateInterrupt();
        }

        public override void OnGPIO(int number, bool value)
        {
            if(number == 32)
            {
                if(!value)
                {
                    SoftwareReset();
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
            pointer = data[0] & 0x7F;
            for(var i = 1; i < data.Length; i++)
            {
                Set(pointer, data[i]);
                pointer = (pointer + 1) & 0x7F;
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = (byte)Get(pointer);
                if((pointer == 0x10 || pointer == 0x11) && (regs[0x1F] & 1) == 0)
                {
                    regs[pointer + 8] = 0;      // InterruptSource of that bank (assumed auto-clear)
                    regs[pointer + 10] = 0;     // EventStatus
                }
                pointer = (pointer + 1) & 0x7F;
            }
            UpdateInterrupt();
            return r;
        }

        public void FinishTransmission()
        {
        }

        protected override int Drive(int pin)
        {
            if(IsInput(pin))
            {
                return 0;
            }
            bool high;
            if(LedEnabled(pin))
            {
                high = Intensity(pin) == 0;
            }
            else
            {
                high = Bit(0x10, pin);
            }
            if(high)
            {
                return Bit(0x0A, pin) ? 0 : 1;
            }
            return -1;
        }

        protected override int Pull(int pin)
        {
            return Bit(0x06, pin) ? 1 : Bit(0x08, pin) ? -1 : 0;
        }

        protected override void OnPinsChanged(int changed)
        {
            var levels = Levels;
            var sense = (uint)(regs[0x14] << 24 | regs[0x15] << 16 | regs[0x16] << 8 | regs[0x17]);
            var mask = Word(0x12);
            var source = Word(0x18);
            var events = Word(0x1A);
            for(var pin = 0; pin < 16; pin++)
            {
                if((changed & (1 << pin)) == 0 || !IsInput(pin) || (mask & (1 << pin)) != 0)
                {
                    continue;
                }
                var edges = (sense >> (2 * pin)) & 3;
                var rising = (levels & (1 << pin)) != 0;
                if((rising && (edges & 1) != 0) || (!rising && (edges & 2) != 0))
                {
                    source |= 1 << pin;
                    events |= 1 << pin;
                }
            }
            SetWord(0x18, source);
            SetWord(0x1A, events);
            UpdateInterrupt();
        }

        private bool IsInput(int pin) => Bit(0x0E, pin);

        private bool LedEnabled(int pin) => Bit(0x20, pin);

        // a pin's bit of the register pair at b (B register: pins 15-8, A register b+1: pins 7-0)
        private bool Bit(int b, int pin) => (Word(b) & (1 << pin)) != 0;

        private int Word(int b) => regs[b] << 8 | regs[b + 1];

        private void SetWord(int b, int v)
        {
            regs[b] = (byte)(v >> 8);
            regs[b + 1] = (byte)v;
        }

        private int Get(int a)
        {
            switch(a)
            {
            case 0x10:
            case 0x11:
            {
                var port = a == 0x10 ? 1 : 0;
                var dir = regs[a - 2];
                var pins = (Levels >> (8 * port)) & 0xFF;
                var input = (pins ^ regs[a - 4]) & dir;
                return input | (regs[a] & ~dir & 0xFF);
            }
            case 0x27:
            case 0x28:
                return 0xFF;    // keypad engine not modelled: no key
            case 0x7D:
                return 0;
            default:
                return regs[a];
            }
        }

        private void Set(int a, byte v)
        {
            switch(a)
            {
            case 0x18: case 0x19: case 0x1A: case 0x1B:
            {
                // write 1 to clear: InterruptSource clears EventStatus too, and the other way round
                var pair = a & 1;
                regs[0x18 + pair] &= (byte)~v;
                regs[0x1A + pair] &= (byte)~v;
                UpdateInterrupt();
                return;
            }
            case 0x27: case 0x28:
                return;
            case 0x7D:
                if(resetKey && v == 0x34)
                {
                    SoftwareReset();
                }
                resetKey = v == 0x12;
                return;
            default:
                regs[a] = v;
                if(a == 0x25 || a == 0x26)
                {
                    this.Log(LogLevel.Debug, "keypad configuration 0x{0:X2} = 0x{1:X2} (keypad engine not modelled)", a, v);
                }
                break;
            }
            UpdatePins();
        }

        private void SoftwareReset()
        {
            Defaults();
            Resets++;
            UpdatePins();
            UpdateInterrupt();
        }

        private void Defaults()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x0E] = regs[0x0F] = 0xFF;     // assumed: all inputs
            regs[0x10] = regs[0x11] = 0xFF;     // assumed
            regs[0x12] = regs[0x13] = 0xFF;     // interrupts masked (SparkFun's begin() check)
            resetKey = false;
        }

        private void UpdateInterrupt()
        {
            var active = InterruptActive;
            if(active && !lastInterrupt)
            {
                Interrupts++;
            }
            lastInterrupt = active;
            NINT.Set(!active);
        }

        private static readonly int[] IonAddress =
            { 0x2A, 0x2D, 0x30, 0x33, 0x36, 0x3B, 0x40, 0x45, 0x4A, 0x4D, 0x50, 0x53, 0x56, 0x5B, 0x60, 0x65 };

        private readonly byte[] regs = new byte[0x80];
        private int pointer;
        private bool resetKey, lastInterrupt;
    }
}
