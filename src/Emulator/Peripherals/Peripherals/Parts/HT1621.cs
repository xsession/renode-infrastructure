//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// HT1621 (Holtek) 32 x 4 RAM-mapped LCD controller and driver, on its serial interface (HT1621 data sheet rev. 3.21:
    /// command format, timing diagrams, command summary). GPIO inputs: 0 CS, 1 WR, 2 DATA as the MCU drives it (wire
    /// the open-drain "bus" view, AVR port output 8+n), 3 RD (optional). <see cref="Data"/> goes to the DATA pin's input:
    /// the chip's output while it is read (high otherwise).
    /// <list type="bullet">
    /// <item>CS high resets the interface; with CS low, DATA is taken at the rising edge of WR. The first three bits
    /// are the mode: 100 command, 101 write (and read-modify-write), 110 read.</item>
    /// <item>Command mode: 9-bit commands C8..C0 follow one after the other (the mode ID is not repeated). SYS DIS
    /// 0000-0000-X, SYS EN 0000-0001-X, LCD OFF 0000-0010-X, LCD ON 0000-0011-X, TIMER/WDT/TONE/IRQ/clock-source
    /// commands, BIAS 0010-abXc-X (c = 1: 1/3 bias, 0: 1/2; ab = 00, 01, 10: 2, 3, 4 commons), TEST 1110-0000-X,
    /// NORMAL 1110-0011-X. Power-on defaults: SYS DIS, LCD OFF, TONE OFF, RC 256K, IRQ DIS, F128, NORMAL.</item>
    /// <item>Write: address A5..A0 (MSB first), then data D0, D1, D2, D3 (COM0..COM3 of segment line SEG[address]),
    /// then the next address's D0..D3 and so on. Read: address, then the RAM bits come out D0..D3 at the falling
    /// edges of RD, addresses incrementing. Read-modify-write (101 with RD): D0..D3 of an address are read with RD,
    /// then written with WR, then the next address.</item>
    /// </list>
    /// The LCD shows the RAM while the oscillator (SYS EN) and the bias generator (LCD ON) are on.
    /// Not in the data sheet, so chosen here: the RAM starts at 0; addresses past 31 wrap within 0-31. Not modelled:
    /// the time base, watchdog, IRQ and tone outputs (their settings are kept).
    /// With <c>layout: "six-digit"</c> the model reads the RAM as the common 6-digit module with three battery bars
    /// (the "HT1621 LCD module" the valerionew HT1621 library drives): digits on SEG10/11 (leftmost) down to SEG0/1
    /// (rightmost), SEG 2k = {D0: point/bar, D1: C, D2: B, D3: A}, SEG 2k+1 = {D0: D, D1: E, D2: G, D3: F}; D0 of SEG0,
    /// 2, 4 are the points after digits 5, 4, 3 (counted from 1 on the left); D0 of SEG6, 8, 10 battery bars 1-3.
    /// This map comes from that library's code (charToSegBits: '2' = 0111110 has B but not C, '1' = 1100000 is B and C, so
    /// bit 6 = D1 = C, bit 5 = D2 = B) and its extras/segment-map.jpg (which SEG pair is which digit, where the points and the
    /// battery bars are); no data sheet of the glass was found.
    /// <see cref="Segments"/> (for Video.SegmentDisplay, bit 0 = A ... bit 7 = point), <see cref="Text"/>,
    /// <see cref="Battery"/>; as a picture the RAM is 32 columns x 4 COM rows.
    /// </summary>
    public class HT1621 : IGPIOReceiver, Video.IDisplayFrameSource
    {
        public HT1621(IMachine machine, string layout = "")
        {
            sixDigit = layout == "six-digit";
            Data = new GPIO();
            Reset();
        }

        public GPIO Data { get; }

        public bool SystemOn { get; private set; }

        public bool LcdOn { get; private set; }

        /// <summary>The LCD shows the RAM (SYS EN and LCD ON).</summary>
        public bool Showing => SystemOn && LcdOn;

        /// <summary>2 or 3 (1/2 or 1/3 bias).</summary>
        public int Bias { get; private set; }

        public int Commons { get; private set; }

        public bool ToneOn { get; private set; }

        public string ClockSource { get; private set; }

        public bool TestMode { get; private set; }

        /// <summary>Commands received.</summary>
        public int Commands { get; private set; }

        /// <summary>The last command, the 8 bits C8..C1.</summary>
        public int LastCommand { get; private set; }

        /// <summary>The 32 RAM nibbles (D3..D0 as a hex digit), address 0 first.</summary>
        public string Ram => string.Concat(ram.Select(n => n.ToString("X")));

        /// <summary>RAM nibble at an address.</summary>
        public int Nibble(int address) => address >= 0 && address < 32 ? ram[address] : -1;

        /// <summary>Segment line seg (0-31) at common com (0-3) is on in the RAM.</summary>
        public bool Segment(int seg, int com) => seg >= 0 && seg < 32 && com >= 0 && com < 4 && (ram[seg] >> com & 1) != 0;

        public int FrameWidth => 32;

        public int FrameHeight => 4;

        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            var frame = new byte[32 * 4];
            for(var com = 0; com < 4; com++)
            {
                for(var seg = 0; seg < 32; seg++)
                {
                    frame[com * 32 + seg] = (byte)(Showing && com < Commons && Segment(seg, com) ? 255 : 0);
                }
            }
            return frame;
        }

        /// <summary>The six digits (layout "six-digit"), left to right, bit 0 = A ... bit 6 = G, bit 7 = the point after the digit.</summary>
        public string Segments => string.Join(" ", Enumerable.Range(0, 6).Select(i => (Showing ? DigitCode(i) : 0).ToString("X2")));

        /// <summary>The six digits as text ('?' for a pattern that is no character, '.' for a point).</summary>
        public string Text
        {
            get
            {
                if(!Showing)
                {
                    return "";
                }
                var sb = new StringBuilder();
                for(var i = 0; i < 6; i++)
                {
                    var code = DigitCode(i);
                    var idx = Array.IndexOf(Glyphs, (byte)(code & 0x7F));
                    sb.Append(idx >= 0 ? GlyphChars[idx] : '?');
                    if((code & 0x80) != 0)
                    {
                        sb.Append('.');
                    }
                }
                return sb.ToString();
            }
        }

        /// <summary>Battery bars lit (layout "six-digit"), 0-3.</summary>
        public int Battery => !Showing || !sixDigit ? 0 : new[] { 6, 8, 10 }.Count(a => (ram[a] & 1) != 0);

        public void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            SystemOn = false;
            LcdOn = false;
            ToneOn = false;
            Bias = 2;
            Commons = 4;
            ClockSource = "RC256K";
            TestMode = false;
            Commands = 0;
            LastCommand = 0;
            cs = wr = rd = dataIn = true;
            Idle();
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
                if(value != cs)
                {
                    cs = value;
                    Idle();
                }
                break;
            case 1:
                if(value && !wr && !cs)
                {
                    WrRising();
                }
                wr = value;
                break;
            case 2:
                dataIn = value;
                break;
            case 3:
                if(!value && rd && !cs)
                {
                    RdFalling();
                }
                rd = value;
                break;
            }
        }

        private void Idle()
        {
            mode = 0;
            idBits = 0;
            bits = 0;
            value = 0;
            addressBits = 0;
            readBit = 0;
            Data.Set(true);
        }

        private void WrRising()
        {
            var bit = dataIn ? 1 : 0;
            if(idBits < 3)
            {
                mode = (mode << 1) | bit;
                idBits++;
                return;
            }
            switch(mode)
            {
            case 0b100:
                value = (value << 1) | bit;
                if(++bits == 9)
                {
                    Command(value >> 1);
                    value = 0;
                    bits = 0;
                }
                break;
            case 0b101:
            case 0b110:
                if(addressBits < 6)
                {
                    address = (address << 1 | bit) & 0x3F;
                    if(++addressBits == 6)
                    {
                        address &= 0x1F;
                        bits = 0;
                        readBit = 0;
                    }
                    return;
                }
                if(mode == 0b110)
                {
                    return;
                }
                if(bit != 0)
                {
                    ram[address] |= (byte)(1 << bits);
                }
                else
                {
                    ram[address] &= (byte)~(1 << bits);
                }
                if(++bits == 4)
                {
                    bits = 0;
                    readBit = 0;
                    address = (address + 1) & 0x1F;
                }
                break;
            }
        }

        private void RdFalling()
        {
            if(idBits < 3 || addressBits < 6 || (mode != 0b110 && mode != 0b101))
            {
                return;
            }
            if(mode == 0b101)
            {
                // read-modify-write: the bits of the address about to be written
                Data.Set(readBit < 4 && (ram[address] >> readBit & 1) != 0);
                readBit++;
                return;
            }
            Data.Set((ram[address] >> readBit & 1) != 0);
            if(++readBit == 4)
            {
                readBit = 0;
                address = (address + 1) & 0x1F;
            }
        }

        private void Command(int c)
        {
            Commands++;
            LastCommand = c;
            if(c == 0x00)
            {
                SystemOn = false;
                LcdOn = false;
            }
            else if(c == 0x01)
            {
                SystemOn = true;
            }
            else if(c == 0x02)
            {
                LcdOn = false;
            }
            else if(c == 0x03)
            {
                LcdOn = true;
            }
            else if(c == 0x08)
            {
                ToneOn = false;
            }
            else if(c == 0x09)
            {
                ToneOn = true;
            }
            else if((c & 0xFC) == 0x14)
            {
                ClockSource = "XTAL32K";
            }
            else if((c & 0xFC) == 0x18)
            {
                ClockSource = "RC256K";
            }
            else if((c & 0xFC) == 0x1C)
            {
                ClockSource = "EXT256K";
            }
            else if((c & 0xF0) == 0x20)
            {
                Bias = (c & 1) != 0 ? 3 : 2;
                var ab = (c >> 2) & 3;
                Commons = ab == 0 ? 2 : ab == 1 ? 3 : 4;
            }
            else if(c == 0xE0)
            {
                TestMode = true;
            }
            else if(c == 0xE3)
            {
                TestMode = false;
            }
        }

        // digit i (0 = leftmost) of the six-digit glass, as a standard 7-segment code
        private int DigitCode(int i)
        {
            if(!sixDigit || i < 0 || i > 5)
            {
                return 0;
            }
            var a = 10 - 2 * i;
            int lo = ram[a], hi = ram[a + 1];
            var code = 0;
            if((lo & 8) != 0) { code |= 0x01; }     // A
            if((lo & 4) != 0) { code |= 0x02; }     // B
            if((lo & 2) != 0) { code |= 0x04; }     // C
            if((hi & 1) != 0) { code |= 0x08; }     // D
            if((hi & 2) != 0) { code |= 0x10; }     // E
            if((hi & 8) != 0) { code |= 0x20; }     // F
            if((hi & 4) != 0) { code |= 0x40; }     // G
            // the point after digit i is D0 of the next digit's SEG 2k (digits 3-5 only, SEG4, 2, 0)
            if(i >= 2 && i <= 4 && (ram[a - 2] & 1) != 0)
            {
                code |= 0x80;
            }
            return code;
        }

        private static readonly byte[] Glyphs = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F, 0x77, 0x7C, 0x39, 0x5E, 0x79, 0x71, 0x40, 0x00, 0x76, 0x38, 0x73, 0x3E, 0x54, 0x5C, 0x63 };
        private const string GlyphChars = "0123456789AbCdEF- HLPUno°";

        private readonly bool sixDigit;
        private readonly byte[] ram = new byte[32];
        private bool cs, wr, rd, dataIn;
        private int mode, idBits, bits, value, address, addressBits, readBit;
    }
}
