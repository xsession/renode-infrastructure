//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Globalization;
using System.Text;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// RDM6300 125 kHz EM4100 (EM4102) RFID reader module, a transmit-only UART device (9600 8N1). Attach it by passing an
    /// MCU UART (or a <see cref="PinUART"/> on SoftwareSerial pins) as <c>uart</c>.
    /// While a card is in the field (<see cref="Present"/>) the module sends 14 bytes every <see cref="RepeatInterval"/> s
    /// (65 ms, the rdm6300 Arduino library's description of the module): 0x02, the card's 5 bytes as 10 ASCII hex
    /// characters (the version / customer byte, then the 32-bit tag number, most significant first), the XOR of the 5
    /// bytes as 2 ASCII hex characters, 0x03 (the frame the rdm6300 library parses and checks).
    /// <see cref="Card"/> is the 10 hex digits (e.g. "0C00A1B2C3"); <see cref="Present"/> also takes 8 digits or a decimal
    /// number (the tag number printed on many cards) and then uses <see cref="Version"/> (0x00 default) as the first byte.
    /// <see cref="Remove"/> takes the card away; <see cref="Tag"/> does both by number.
    /// Not in the sources, so chosen here: upper-case hex letters, the first frame 65 ms after the card arrives (the
    /// reader needs time to read the 64-bit EM4100 stream at 125 kHz / 64 = 512 us a bit, about 33 ms, twice), no frame for
    /// a card that left. Not modelled: other 125 kHz formats (HID, T5577 in other modes), read range, the LED/buzzer pin.
    /// </summary>
    public class RDM6300 : IUART
    {
        public RDM6300(IMachine machine, IUART uart = null, string card = "")
        {
            this.machine = machine;
            this.uart = uart;
            if(!string.IsNullOrEmpty(card))
            {
                Present(card);
            }
        }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public double RepeatInterval { get; set; } = 0.065;

        /// <summary>The first card byte used when <see cref="Present"/> is given only the 32-bit tag number.</summary>
        public int Version { get; set; } = 0;

        /// <summary>The card in the field as 10 hex digits, empty if none.</summary>
        public string Card { get; private set; } = "";

        /// <summary>The 32-bit tag number of the card in the field.</summary>
        public long TagNumber => Card.Length == 10 ? long.Parse(Card.Substring(2), NumberStyles.HexNumber) : 0;

        public int FramesSent { get; private set; }

        /// <summary>The tag number of the card in the field; setting it presents a card with that number (and
        /// <see cref="Version"/>), 0 takes the card away (for a Lab knob).</summary>
        public long Tag
        {
            get => TagNumber;
            set
            {
                if(value <= 0)
                {
                    Remove();
                }
                else
                {
                    Present(Math.Min(value, 0xFFFFFFFFL).ToString());
                }
            }
        }

        /// <summary>Hold a card in the field: 10 hex digits, 8 hex digits, or a decimal tag number.</summary>
        public void Present(string card)
        {
            card = card.Trim();
            string hex;
            if(card.Length == 10 && IsHex(card))
            {
                hex = card;
            }
            else if(card.Length == 8 && IsHex(card))
            {
                hex = (Version & 0xFF).ToString("X2") + card;
            }
            else if(ulong.TryParse(card, out var n) && n <= 0xFFFFFFFF)
            {
                hex = (Version & 0xFF).ToString("X2") + n.ToString("X8");
            }
            else
            {
                throw new RecoverableException("RDM6300: the card is 10 or 8 hex digits or a decimal tag number");
            }
            Card = hex.ToUpperInvariant();
            var g = ++generation;
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                SendFrame();
                PartTime.After(machine, RepeatInterval, tick);
            };
            PartTime.After(machine, RepeatInterval, tick);
        }

        public void Remove()
        {
            generation++;
            Card = "";
        }

        public void Reset()
        {
            FramesSent = 0;
            if(Card.Length > 0)
            {
                Present(Card);
            }
        }

        public void WriteChar(byte value)
        {
            // the module has no receive function
        }

        private void SendFrame()
        {
            var sum = 0;
            for(var i = 0; i < 5; i++)
            {
                sum ^= Convert.ToInt32(Card.Substring(2 * i, 2), 16);
            }
            var text = Card + sum.ToString("X2");
            var bytes = new byte[14];
            bytes[0] = 0x02;
            Encoding.ASCII.GetBytes(text, 0, 12, bytes, 1);
            bytes[13] = 0x03;
            FramesSent++;
            if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
            {
                return;
            }
            foreach(var b in bytes)
            {
                CharReceived?.Invoke(b);
                uart?.WriteChar(b);
            }
        }

        private static bool IsHex(string s)
        {
            foreach(var c in s)
            {
                if(!Uri.IsHexDigit(c))
                {
                    return false;
                }
            }
            return true;
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private int generation;
    }
}
