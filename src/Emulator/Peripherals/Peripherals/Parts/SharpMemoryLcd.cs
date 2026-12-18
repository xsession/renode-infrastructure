//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Sharp memory-in-pixel LCD (LS013B7DH03 128 x 128, LS027B7DH01 400 x 240 and the like: <paramref name="width"/>
    /// x <paramref name="height"/>) on SPI. The chip select SCS is high active, so the model is put on the SPI bus as
    /// an always-selected slave (address -1 on the AVR SPI) and takes bytes only while its SCS input is high.
    /// Inputs: 0 SCS, 1 DISP (low: the glass shows nothing, the memory is kept), 2 EXTCOMIN (counted).
    /// Level 1 is a dark dot: a 0 bit in the pixel memory (1 is white / reflective). Facts: Sharp application note
    /// "Sharp Memory LCDs: Theory, Interfacing, and Programming".
    /// <list type="bullet">
    /// <item>Bytes as they arrive with the bus sending MSB first: the mode byte carries M0 (bit 7) data update,
    /// M1 (bit 6) VCOM, M2 (bit 5) all clear. Data update: then per line the gate line address (1 to height, sent
    /// LSB first by the panel's definition, so it arrives bit-reversed), width / 8 data bytes (the leftmost pixel
    /// first, bit 7) and 8 dummy bits; another address follows or the 8 further dummy bits that end the transfer.
    /// All clear sets every pixel white.</item>
    /// <item>VCOM: the M1 bit of each mode byte (software VCOM) and rising edges on EXTCOMIN (hardware VCOM) are
    /// counted; the polarity must change at least once a second on the glass (the model only counts).</item>
    /// <item>The memory survives SCS low and DISP low; it starts white (the panel's state is undefined at power on).</item>
    /// </list>
    /// </summary>
    public class SharpMemoryLcd : DotMatrixPanel, ISPIPeripheral, IGPIOReceiver
    {
        public SharpMemoryLcd(IMachine machine, int width = 128, int height = 128) : base(width, height)
        {
            bytesPerLine = (Width + 7) / 8;
            memory = new byte[bytesPerLine * Height];
            Reset();
        }

        public bool Selected { get; private set; }
        public bool DisplayOn { get; private set; }
        public bool Vcom { get; private set; }
        public int VcomToggles { get; private set; }
        public int ExtcominPulses { get; private set; }
        public int LinesWritten { get; private set; }
        public int Updates { get; private set; }
        public int Clears { get; private set; }
        public int BadAddresses { get; private set; }

        public override void Reset()
        {
            for(var i = 0; i < memory.Length; i++)
            {
                memory[i] = 0xFF;
            }
            Selected = false;
            DisplayOn = true;
            Vcom = false;
            VcomToggles = 0;
            ExtcominPulses = 0;
            LinesWritten = 0;
            Updates = 0;
            Clears = 0;
            BadAddresses = 0;
            state = State.Idle;
        }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
                if(value && !Selected)
                {
                    state = State.Mode;
                }
                if(!value)
                {
                    state = State.Idle;
                }
                Selected = value;
                break;
            case 1: DisplayOn = value; break;
            case 2:
                if(value && !extcomin)
                {
                    ExtcominPulses++;
                }
                extcomin = value;
                break;
            }
        }

        public byte Transmit(byte b)
        {
            if(!Selected)
            {
                return 0;
            }
            switch(state)
            {
            case State.Mode:
                var vcom = (b & 0x40) != 0;
                if(vcom != Vcom)
                {
                    VcomToggles++;
                    Vcom = vcom;
                }
                if((b & 0x20) != 0)
                {
                    Clears++;
                    for(var i = 0; i < memory.Length; i++)
                    {
                        memory[i] = 0xFF;
                    }
                    state = State.Dummy;
                }
                else if((b & 0x80) != 0)
                {
                    Updates++;
                    state = State.Address;
                }
                else
                {
                    state = State.Dummy;
                }
                break;
            case State.Address:
                var line = Reverse(b);
                if(line == 0)
                {
                    state = State.Dummy;
                    break;
                }
                if(line > Height)
                {
                    BadAddresses++;
                    state = State.Dummy;
                    break;
                }
                current = line - 1;
                index = 0;
                state = State.Data;
                break;
            case State.Data:
                memory[current * bytesPerLine + index] = b;
                if(++index == bytesPerLine)
                {
                    LinesWritten++;
                    state = State.LineTrailer;
                }
                break;
            case State.LineTrailer:
                state = State.Address;
                break;
            }
            return 0;
        }

        public void FinishTransmission()
        {
        }

        private static int Reverse(byte b)
        {
            var r = 0;
            for(var i = 0; i < 8; i++)
            {
                if((b & (1 << i)) != 0)
                {
                    r |= 0x80 >> i;
                }
            }
            return r;
        }

        protected override int Level(int x, int y)
        {
            if(!DisplayOn)
            {
                return 0;
            }
            return ((memory[y * bytesPerLine + x / 8] >> (7 - x % 8)) & 1) == 0 ? 1 : 0;
        }

        private enum State { Idle, Mode, Address, Data, LineTrailer, Dummy }

        private readonly byte[] memory;
        private readonly int bytesPerLine;
        private State state;
        private int current, index;
        private bool extcomin;
    }
}
