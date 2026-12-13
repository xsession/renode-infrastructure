//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// SSD1305 monochrome OLED controller with the 2.23 inch 128x32 glass (UG-2832ALBCG01, PG-2832ALBC). Like the
    /// <see cref="SSD1306"/> with these differences:
    /// <list type="bullet">
    /// <item>The display RAM has 132 columns; the glass shows columns 4 to 131 after segment remap A1.</item>
    /// <item>Commands of its own, all with parameters: area brightness 82, look-up table 91, bank colours 92 and 93, dim mode
    /// setting AB, master configuration AD (external VCC; there is no charge pump 8D), area colour and low power D8.
    /// AC switches the display on dimmed.</item>
    /// <item>The glass is wired for alternative COM pins (DA 12) with C8. Both ways in use show the same picture:
    /// multiplex 1F with pages 0 to 3 (the Waveshare and DFRobot drivers), and multiplex 3F with pages 4 to 7 (Adafruit's).</item>
    /// </list>
    /// </summary>
    public class SSD1305 : SSD1306
    {
        public SSD1305(IMachine machine, int width = 128, int height = 32, int comPins = 0x12, int columnOffset = 4)
            : base(machine, width, height, comPins, 132, columnOffset)
        {
        }

        protected override int Parameters(byte command)
        {
            switch(command)
            {
            case 0x82: case 0xAD: case 0xD8:
                return 1;
            case 0x8D:
                return 0;
            case 0xAB:
                return 3;
            case 0x26: case 0x27: case 0x91: case 0x92: case 0x93:
                return 4;
            default:
                return base.Parameters(command);
            }
        }

        protected override void Execute(byte[] command)
        {
            base.Execute(command[0] == 0xAC ? new byte[] { 0xAF } : command);
        }
    }
}
