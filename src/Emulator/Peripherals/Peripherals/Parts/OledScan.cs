//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The row side of a passive-matrix OLED controller (SSD1306, SH1106, SSD1327, SSD1351): which RAM row a row of
    /// the glass shows. The controller scans <c>mux</c> rows; scan row k shows RAM row (start line + k). Scan rows go
    /// out on COM pins: in order, or reversed (COM scan direction), or interleaved odd/even across the two halves of
    /// the pins ("alternative" or "split" COM configuration), or with the two halves exchanged (left/right remap).
    /// The display offset moves the scan along the pins.
    /// The glass is wired to the pins once, when the module is made: <c>bond*</c> is the configuration under which
    /// glass row y shows scan row y (what the module's driver sends to see the picture upright). Any other
    /// configuration shows on that glass what the real module shows: flipped, interleaved or cut.
    /// </summary>
    public static class OledScan
    {
        /// <summary>The COM pin of scan index <paramref name="index"/> with the odd/even configuration.</summary>
        public static int SplitPin(int index, int coms)
        {
            return (index & 1) == 0 ? index / 2 : coms / 2 + index / 2;
        }

        public static int SplitIndex(int pin, int coms)
        {
            return pin < coms / 2 ? 2 * pin : 2 * (pin - coms / 2) + 1;
        }

        /// <summary>The RAM row that glass row <paramref name="y"/> shows, or -1 when its COM line is not scanned.</summary>
        public static int RamRow(int y, int glassRows, int coms, bool bondSplit, bool bondReverse, bool bondSwap,
            int mux, bool split, bool reverse, bool swap, int offset, int startLine, int ramRows)
        {
            // the pin glass row y is wired to
            var index = bondReverse ? glassRows - 1 - y : y;
            var pin = bondSplit ? SplitPin(index, coms) : index;
            if(bondSwap)
            {
                pin = (pin + coms / 2) % coms;
            }
            // what the controller drives on that pin now
            if(swap)
            {
                pin = (pin + coms / 2) % coms;
            }
            index = split ? SplitIndex(pin, coms) : pin;
            index = ((index - offset) % coms + coms) % coms;
            if(index >= mux)
            {
                return -1;
            }
            var k = reverse ? mux - 1 - index : index;
            return (startLine + k) % ramRows;
        }
    }
}
