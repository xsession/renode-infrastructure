//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TM1621 family (Titan Micro): RAM-mapped 32 x 4 LCD drivers that copy Holtek's HT1621 - same serial protocol (CS, WR,
    /// DATA; 3-bit mode ID 100 command / 101 write / 110 read; 9-bit commands; 6-bit address then D0-D3 per segment line)
    /// and the same command codes. The protocol is done by an inner <see cref="HT1621"/>; this class adds what differs:
    /// <list type="bullet">
    /// <item><c>variant: "TM1621"</c> (SSOP48 / LQFP44): the whole HT1621 - 32 segment lines, RD, the read and
    /// read-modify-write modes, crystal or external clock, two tone frequencies, time base / WDT (LCSC part description
    /// C95857: "4-wire serial interface", 256 kHz RC oscillator, external 32 kHz crystal or 256 kHz source, two buzzer
    /// frequencies, time base and WDT).</item>
    /// <item><c>variant: "TM1621E"</c> (SOP16, TM1621E data sheet V1.2): CS, WR and DATA only (no RD, so no read and
    /// no read-modify-write), mode IDs 101 (WRITE) and 100 (COMMAND) only, and only the commands SYS DIS, SYS EN, LCD OFF,
    /// LCD ON, CLR TIMER, CLR WDT, RC 256K, BIAS &amp; COM, TOPT, TNORMAL. Other commands (TIMER/WDT enable and disable,
    /// tone, XTAL/EXT clock, IRQ, F1-F128) are not in its table: they are counted in <see cref="UnsupportedCommands"/> and
    /// change nothing. Only SEG8, SEG11, SEG14, SEG17, SEG20 and SEG23 are bonded out: the picture and
    /// <see cref="Segment"/> show those six lines (6 x 4 segments).</item>
    /// </list>
    /// GPIO inputs as HT1621: 0 CS, 1 WR, 2 DATA (open-drain view), 3 RD (TM1621 only). <see cref="Data"/> goes to DATA's
    /// input. <c>layout: "six-digit"</c> reads the RAM as the common 6-digit module (see HT1621).
    /// Not in the TM1621E data sheet, so chosen here: what a 110 (read) mode ID does on it - the bits are taken and
    /// nothing is answered.
    /// </summary>
    public class TM1621 : IGPIOReceiver, Video.IDisplayFrameSource
    {
        public TM1621(IMachine machine, string variant = "TM1621", string layout = "")
        {
            Variant = variant.ToUpperInvariant() == "TM1621E" ? "TM1621E" : "TM1621";
            core = new HT1621(machine, layout);
            Data = new GPIO();
            Reset();
        }

        public string Variant { get; }

        public GPIO Data { get; }

        public bool SystemOn => core.SystemOn;

        public bool LcdOn => core.LcdOn;

        public bool Showing => core.Showing;

        public int Bias => core.Bias;

        public int Commons => core.Commons;

        public bool ToneOn => IsE ? false : core.ToneOn;

        public string ClockSource => IsE ? "RC256K" : core.ClockSource;

        public bool TestMode => core.TestMode;

        public int Commands => core.Commands;

        public int LastCommand => core.LastCommand;

        /// <summary>Commands outside the variant's command table (TM1621E), ignored.</summary>
        public int UnsupportedCommands { get; private set; }

        public string Ram => core.Ram;

        public int Nibble(int address) => core.Nibble(address);

        public bool Segment(int seg, int com) => (!IsE || Bonded.Contains(seg)) && core.Segment(seg, com);

        public string Segments => core.Segments;

        public string Text => core.Text;

        public int Battery => core.Battery;

        public void Reset()
        {
            core.Reset();
            UnsupportedCommands = 0;
            seenCommands = 0;
            Data.Set(true);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 3 && IsE)
            {
                return;     // no RD pin
            }
            core.OnGPIO(number, value);
            if(core.Commands != seenCommands)
            {
                seenCommands = core.Commands;
                if(IsE && !Supported(core.LastCommand))
                {
                    // the HT1621 core keeps tone / clock-source settings of such commands; ToneOn and ClockSource hide them
                    UnsupportedCommands++;
                }
            }
            Data.Set(core.Data.IsSet);
        }

        public int FrameWidth => IsE ? Bonded.Length : 32;

        public int FrameHeight => 4;

        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            if(!IsE)
            {
                return core.RenderFrame();
            }
            var frame = new byte[Bonded.Length * 4];
            for(var com = 0; com < 4; com++)
            {
                for(var i = 0; i < Bonded.Length; i++)
                {
                    frame[com * Bonded.Length + i] = (byte)(Showing && com < Commons && core.Segment(Bonded[i], com) ? 255 : 0);
                }
            }
            return frame;
        }

        private bool IsE => Variant == "TM1621E";

        // C8..C1 of the TM1621E command table
        private static bool Supported(int c)
        {
            return c <= 0x03 || (c & 0xFC) == 0x0C || (c & 0xFC) == 0x18 || (c & 0xF0) == 0x20 || c == 0xE0 || c == 0xE3;
        }

        private static readonly int[] Bonded = { 8, 11, 14, 17, 20, 23 };

        private readonly HT1621 core;
        private int seenCommands;
    }
}
