//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The part the Sitronix reflective low-power monochrome LCD drivers <see cref="ST7302"/> and <see cref="ST7305"/>
    /// share (ST7302 V0.0 and ST7305 V0.2 data sheets): SPI with D/C# on GPIO input 0 (or the 8080 bus on GPIO pins,
    /// <see cref="Parallel8080"/>), RES# on input 4. Level 1 is a dark dot (a 1 bit in RAM).
    /// <list type="bullet">
    /// <item>RAM cells: with 3Ah data format BPS = 1 a cell is 3 bytes = 12 sources x 2 gate lines; byte bits from D7:
    /// source 1 upper line, source 1 lower line, source 2 upper, ... (P1-P24). X addresses a cell, Y a pair of gate
    /// lines. 2Ah CASET (XS, XE), 2Bh RASET (YS, YE), 2Ch write: from (XS, YS), X moves on after each cell and at XE
    /// goes back to XS with the next Y (to YE, then YS).</item>
    /// <item>36h MADCTL: MY (D7) reverses the Y address, MX (D6) the X address (cell order), DO (D3) the order of the
    /// 12 sources inside a cell, MV (D5) writes Y first (kept as a flag of the write order), GS (D2) kept. Applied at
    /// write time here (the address mapping of the write).</item>
    /// <item>01h software reset, 10h / 11h sleep in / out, 20h / 21h inversion off / on, 28h / 29h display off / on,
    /// 38h / 39h high / low power mode, B0h gate line setting (lines = 4 x the value, kept), 3Ah data format; the
    /// analogue set-up commands are taken with any number of parameters (parameters are the bytes with D/C# high
    /// until the next command).</item>
    /// <item>The glass: <paramref name="width"/> x <paramref name="height"/> dots, wired so that under MADCTL
    /// <paramref name="bondMadctl"/> with the window from cell <paramref name="firstCell"/> and Y address
    /// <paramref name="firstY"/> glass pixel (x, y) shows source x of the window and gate line y.</item>
    /// </list>
    /// </summary>
    public abstract class SitronixReflectiveLcd : DotMatrixPanel, ISPIPeripheral, IGPIOReceiver
    {
        protected SitronixReflectiveLcd(int width, int height, int cellLow, int cellHigh, int yAddresses, int bondMadctl,
            int firstCell, int firstY) : base(width, height)
        {
            this.cellLow = cellLow;
            this.cellHigh = cellHigh;
            this.yAddresses = yAddresses;
            cells = cellHigh + 1;
            ram = new bool[2 * yAddresses, 12 * cells];
            bus = new Parallel8080((dc, d) => Byte(dc, (byte)d), Reset);
            glassSource = new int[width];
            glassLine = new int[height];
            for(var x = 0; x < width; x++)
            {
                glassSource[x] = PhysicalSource(bondMadctl, firstCell + x / 12, x % 12);
            }
            for(var y = 0; y < height; y++)
            {
                glassLine[y] = 2 * PhysicalY(bondMadctl, firstY + y / 2) + y % 2;
            }
            Reset();
        }

        public bool DisplayOn { get; private set; }
        public bool Sleep { get; private set; }
        public bool Inverted { get; private set; }
        public bool LowPower { get; private set; }
        public int Madctl { get; private set; }
        public int DataFormat { get; private set; }
        public int GateLines { get; private set; }
        public int X => x;
        public int Y => y;
        public int Commands { get; private set; }
        public long DataWrites { get; private set; }

        public override void Reset()
        {
            Array.Clear(ram, 0, ram.Length);
            SoftwareReset();
        }

        private void SoftwareReset()
        {
            DisplayOn = false;
            Sleep = true;
            Inverted = false;
            LowPower = false;
            Madctl = 0;
            DataFormat = 0x11;
            GateLines = 2 * yAddresses;
            xs = cellLow;
            xe = cellHigh;
            ys = 0;
            ye = yAddresses - 1;
            x = xs;
            y = ys;
            sub = 0;
            command = -1;
            parameters.Clear();
            Commands = 0;
            DataWrites = 0;
        }

        public byte Transmit(byte data)
        {
            Byte(bus.DataSelected, data);
            return 0;
        }

        public void FinishTransmission()
        {
        }

        public void OnGPIO(int number, bool value)
        {
            bus.OnGPIO(number, value);
        }

        public void Byte(bool dc, byte b)
        {
            if(!dc)
            {
                Commands++;
                command = b;
                parameters.Clear();
                Command(b);
                return;
            }
            if(command == 0x2C)
            {
                WriteData(b);
                return;
            }
            if(command < 0)
            {
                return;
            }
            parameters.Add(b);
            var p = parameters;
            switch(command)
            {
            case 0x2A:
                if(p.Count == 2)
                {
                    xs = p[0];
                    xe = p[1];
                }
                break;
            case 0x2B:
                if(p.Count == 2)
                {
                    ys = p[0];
                    ye = p[1];
                }
                break;
            case 0x36: if(p.Count == 1) { Madctl = p[0]; } break;
            case 0x3A: if(p.Count == 1) { DataFormat = p[0]; } break;
            case 0xB0: if(p.Count == 1) { GateLines = 4 * p[0]; } break;
            }
        }

        private void Command(byte c)
        {
            switch(c)
            {
            case 0x01: SoftwareReset(); break;
            case 0x10: Sleep = true; break;
            case 0x11: Sleep = false; break;
            case 0x20: Inverted = false; break;
            case 0x21: Inverted = true; break;
            case 0x28: DisplayOn = false; break;
            case 0x29: DisplayOn = true; break;
            case 0x38: LowPower = false; break;
            case 0x39: LowPower = true; break;
            case 0x2C:
                x = xs;
                y = ys;
                sub = 0;
                break;
            }
        }

        private void WriteData(byte b)
        {
            DataWrites++;
            var py = PhysicalY(Madctl, y);
            for(var i = 0; i < 4; i++)
            {
                var src = PhysicalSource(Madctl, x, 4 * sub + i);
                if(py >= 0 && py < yAddresses && src >= 0 && src < 12 * cells)
                {
                    ram[2 * py, src] = ((b >> (7 - 2 * i)) & 1) != 0;
                    ram[2 * py + 1, src] = ((b >> (6 - 2 * i)) & 1) != 0;
                }
            }
            if(++sub < 3)
            {
                return;
            }
            sub = 0;
            if((Madctl & 0x20) == 0)
            {
                if(x++ >= xe)
                {
                    x = xs;
                    if(y++ >= ye)
                    {
                        y = ys;
                    }
                }
            }
            else if(y++ >= ye)
            {
                y = ys;
                if(x++ >= xe)
                {
                    x = xs;
                }
            }
        }

        private int PhysicalSource(int madctl, int cell, int index)
        {
            var c = (madctl & 0x40) != 0 ? cellLow + cellHigh - cell : cell;
            var i = (madctl & 0x08) != 0 ? 11 - index : index;
            return 12 * c + i;
        }

        private int PhysicalY(int madctl, int address)
        {
            return (madctl & 0x80) != 0 ? yAddresses - 1 - address : address;
        }

        protected override int Level(int gx, int gy)
        {
            if(!DisplayOn || Sleep)
            {
                return 0;
            }
            var line = glassLine[gy];
            var src = glassSource[gx];
            if(line < 0 || line >= 2 * yAddresses || src < 0 || src >= 12 * cells)
            {
                return 0;
            }
            var v = ram[line, src];
            return v != Inverted ? 1 : 0;
        }

        private readonly int cellLow, cellHigh, yAddresses, cells;
        private readonly bool[,] ram;
        private readonly int[] glassSource, glassLine;
        private readonly Parallel8080 bus;
        private readonly List<byte> parameters = new List<byte>();
        private int xs, xe, ys, ye, x, y, sub, command;
    }
}
