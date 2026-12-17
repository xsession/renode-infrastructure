//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TLC5940 16-channel LED sink driver with 12-bit grayscale PWM and 6-bit dot correction (TI SLVS515D), or a chain of
    /// <c>devices</c> of them (SOUT to SIN). GPIO inputs: 0 SIN, 1 SCLK, 2 XLAT, 3 BLANK, 4 GSCLK, 5 VPRG (logic level:
    /// low = grayscale mode, high = dot correction mode), 6 DCPRG. Outputs: <see cref="Sout"/>, <see cref="Xerr"/>
    /// (open drain, true = released) and GPIO outputs 0..16 x devices - 1, high while OUTn sinks current.
    /// From the data sheet (8.3.1, 8.4.1-8.4.5):
    /// <list type="bullet">
    /// <item>SIN is shifted in at the rising edge of SCLK, MSB first; the shift register is 192 bits per device in
    /// grayscale mode (VPRG low) and 96 bits in dot correction mode (VPRG high). SOUT is the register's MSB.</item>
    /// <item>XLAT high copies the shift register to the GS register (VPRG low) or the DC register (VPRG high); new
    /// grayscale data are valid at once. The first GS input after dot correction needs one more SCLK pulse after XLAT
    /// to complete the grayscale update (taken here: the GS register is written at that pulse, which shifts nothing).</item>
    /// <item>After a GS latch the shift register holds the status information data (SID), first out: LOD15..LOD0, TEF,
    /// 7 reserved bits, the 96 dot correction bits (of the EEPROM while DCPRG is low, of the DC register while high),
    /// 72 reserved bits (taken as 0). LOD bits are latched when XLAT returns low.</item>
    /// <item>Packets: GS = 12 bits per channel, OUT15 MSB first (channel n = bits 12n..12n+11 counted from the last bit
    /// shifted in); DC = 6 bits per channel the same way. In a chain the device nearest the MCU is channels 0-15.</item>
    /// <item>The PWM cycle starts when BLANK falls. The first GSCLK rising edge after it switches on every output with
    /// a nonzero GS value; outputs switch off when the counter reaches their value; at FFFh the counter stops and
    /// all outputs are off. BLANK high turns all outputs off and resets the counter.</item>
    /// <item>Brightness GSn / 4095 (equation 8), current DCn / 63 of Imax (equation 7); the DC EEPROM holds 3Fh from
    /// the factory.</item>
    /// </list>
    /// Doubt: the sheet's wording ("switched off when equal to the counter") is ambiguous by one count; this model keeps an
    /// output on for GSn GSCLK periods, as the TLC5947 data sheet draws the same comparison (Figure 18).
    /// SIN/SCLK come either as GPIO (bit-banged) or as hardware SPI bytes (<see cref="Transmit"/>, register the model
    /// at the SPI master with no chip select, e.g. <c>@ spi -1</c> on an AVR). <c>dcprgHigh</c>: DCPRG tied to VCC
    /// (the Tlc5940 library's wiring), used until GPIO input 6 is driven.
    /// Not in the data sheet, so chosen here: the DC register starts at 63 (the sheet: unknown after power-on), the GS
    /// and shift registers at 0.
    /// Not modelled: EEPROM programming (VPRG at 22 V), output delays, LED currents. LED open detection and thermal
    /// error come from <see cref="OpenLeds"/> and <see cref="Overheated"/>.
    /// <see cref="Duty"/> gives GSn / 4095, <see cref="OnClocks"/> the GSCLK periods channel n was on in the last
    /// cycle; as a picture the chain is one row of LEDs at GSn/4095 x DCn/63 brightness.
    /// </summary>
    public class TLC5940 : IGPIOReceiver, ISPIPeripheral, INumberedGPIOOutput, Video.IDisplayFrameSource
    {
        public TLC5940(IMachine machine, int devices = 1, bool dcprgHigh = false)
        {
            this.devices = Math.Max(1, devices);
            this.dcprgHigh = dcprgHigh;
            Channels = 16 * this.devices;
            shift = new bool[192 * this.devices];
            gs = new int[Channels];
            dc = new int[Channels];
            eeprom = Enumerable.Repeat(0x3F, Channels).ToArray();
            on = new bool[Channels];
            onAt = new int[Channels];
            onClocks = new int[Channels];
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Channels; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Sout = new GPIO();
            Xerr = new GPIO();
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public GPIO Sout { get; }

        public GPIO Xerr { get; }

        public int Channels { get; }

        public int FrameWidth => Channels;

        public int FrameHeight => 1;

        public bool FrameIsGrey => true;

        public byte[] RenderFrame()
        {
            return Enumerable.Range(0, Channels).Select(n => (byte)Math.Round(255.0 * Duty(n) * DotCorrection(n) / 63.0)).ToArray();
        }

        public void Reset()
        {
            // the data sheet says the shift, DC and GS registers are unknown after power-on
            Array.Clear(shift, 0, shift.Length);
            Array.Clear(gs, 0, gs.Length);
            for(var n = 0; n < dc.Length; n++)
            {
                dc[n] = 0x3F;
            }
            Array.Clear(on, 0, on.Length);
            Array.Clear(onClocks, 0, onClocks.Length);
            sin = sclk = xlat = gsclk = vprg = false;
            dcprg = dcprgHigh;
            blank = true;
            counter = 0;
            extraSclk = false;
            pendingGs = null;
            Latches = 0;
            DcLatches = 0;
            Cycles = 0;
            GsClocks = 0;
            Sout.Set(false);
            UpdateXerr();
        }

        /// <summary>Channels whose LED is open (bit n = OUTn), for LED open detection.</summary>
        public ulong OpenLeds { get; set; }

        /// <summary>Junction above the thermal error threshold (TEF).</summary>
        public bool Overheated
        {
            get => overheated;
            set
            {
                overheated = value;
                UpdateXerr();
            }
        }

        public bool Blank => blank;

        /// <summary>XLAT rising edges that wrote the GS register.</summary>
        public int Latches { get; private set; }

        /// <summary>XLAT rising edges that wrote the DC register.</summary>
        public int DcLatches { get; private set; }

        /// <summary>Grayscale cycles ended, by reaching 4096 GSCLK pulses or by BLANK after at least one pulse.</summary>
        public int Cycles { get; private set; }

        /// <summary>GSCLK rising edges while BLANK was low.</summary>
        public long GsClocks { get; private set; }

        /// <summary>The grayscale counter.</summary>
        public int Counter => counter;

        public int Grayscale(int n) => n >= 0 && n < Channels ? gs[n] : -1;

        /// <summary>The DC register value of channel n.</summary>
        public int DcRegister(int n) => n >= 0 && n < Channels ? dc[n] : -1;

        /// <summary>The dot correction in use: the DC register while DCPRG is high, the EEPROM while low.</summary>
        public int DotCorrection(int n) => n < 0 || n >= Channels ? -1 : dcprg ? dc[n] : eeprom[n];

        /// <summary>Set the DC EEPROM of channel n (as factory programmed: 63).</summary>
        public void SetEeprom(int n, int value)
        {
            if(n >= 0 && n < Channels)
            {
                eeprom[n] = value & 0x3F;
            }
        }

        /// <summary>Brightness of channel n: GSn / 4095 (0 while BLANK is high).</summary>
        public double Duty(int n) => n < 0 || n >= Channels || blank ? 0 : gs[n] / 4095.0;

        /// <summary>GSCLK periods channel n was on in the last finished cycle (or so far in this one, once it went off);
        /// a cycle cut by BLANK counts the periods up to BLANK.</summary>
        public int OnClocks(int n) => n >= 0 && n < Channels ? onClocks[n] : -1;

        public bool Output(int n) => n >= 0 && n < Channels && on[n];

        /// <summary>The grayscale values, channel 0 first.</summary>
        public string Values => string.Join(" ", gs);

        /// <summary>The shift register as hex, first bit out first (its length depends on VPRG).</summary>
        public string ShiftRegister
        {
            get
            {
                var len = Length;
                var s = "";
                for(var i = len - 4; i >= 0; i -= 4)
                {
                    var v = (shift[i + 3] ? 8 : 0) | (shift[i + 2] ? 4 : 0) | (shift[i + 1] ? 2 : 0) | (shift[i] ? 1 : 0);
                    s += v.ToString("X");
                }
                return s;
            }
        }

        /// <summary>Hardware SPI (mode 0, MSB first): each byte is 8 SCLK pulses with the bits on SIN; returns what SOUT
        /// put out before each rising edge (wire MISO to SOUT).</summary>
        public byte Transmit(byte data)
        {
            SpiBytes++;
            var r = 0;
            for(var b = 7; b >= 0; b--)
            {
                r = (r << 1) | (shift[Length - 1] ? 1 : 0);
                sin = (data >> b & 1) != 0;
                SclkRising();
            }
            return (byte)r;
        }

        public void FinishTransmission()
        {
        }

        /// <summary>Bytes received through <see cref="Transmit"/>.</summary>
        public int SpiBytes { get; private set; }

        /// <summary>XLAT and BLANK rising edges seen.</summary>
        public int XlatEdges { get; private set; }

        public int BlankEdges { get; private set; }

        public void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:
                sin = value;
                break;
            case 1:
                if(value && !sclk)
                {
                    SclkRising();
                }
                sclk = value;
                break;
            case 2:
                if(value && !xlat)
                {
                    XlatEdges++;
                    XlatRising();
                }
                else if(!value && xlat)
                {
                    XlatFalling();
                }
                xlat = value;
                break;
            case 3:
                if(value == blank)
                {
                    return;
                }
                blank = value;
                if(value)
                {
                    BlankEdges++;
                    // BLANK ends the cycle: an output still on was on through the last counted GSCLK period
                    for(var n = 0; n < Channels; n++)
                    {
                        if(on[n])
                        {
                            onClocks[n] = counter - onAt[n] + 1;
                        }
                        SetOutput(n, false);
                    }
                    if(counter > 0 && counter < 4096)
                    {
                        Cycles++;
                    }
                    counter = 0;
                }
                break;
            case 4:
                if(value && !gsclk && !blank)
                {
                    GsclkRising();
                }
                gsclk = value;
                break;
            case 5:
                vprg = value;
                break;
            case 6:
                dcprg = value;
                break;
            }
        }

        private int Length => (vprg ? 96 : 192) * devices;

        private void SclkRising()
        {
            if(extraSclk)
            {
                extraSclk = false;
                if(pendingGs != null)
                {
                    Array.Copy(pendingGs, gs, gs.Length);
                    pendingGs = null;
                    Latches++;
                }
                return;
            }
            var len = Length;
            for(var i = len - 1; i > 0; i--)
            {
                shift[i] = shift[i - 1];
            }
            shift[0] = sin;
            Sout.Set(shift[len - 1]);
        }

        private void XlatRising()
        {
            if(vprg)
            {
                for(var n = 0; n < Channels; n++)
                {
                    dc[n] = Field(6 * n, 6);
                }
                DcLatches++;
                afterDc = true;
                return;
            }
            var values = Enumerable.Range(0, Channels).Select(n => Field(12 * n, 12)).ToArray();
            if(afterDc)
            {
                afterDc = false;
                extraSclk = true;
                pendingGs = values;
            }
            else
            {
                Array.Copy(values, gs, gs.Length);
                Latches++;
            }
            loadSid = true;
        }

        private void XlatFalling()
        {
            if(!loadSid || vprg)
            {
                return;
            }
            loadSid = false;
            // the status information data of every device, device 0 in the low 192 bits
            Array.Clear(shift, 0, shift.Length);
            for(var d = 0; d < devices; d++)
            {
                var top = 192 * d + 191;      // the device's first bit out
                for(var k = 0; k < 16; k++)
                {
                    var n = 16 * d + 15 - k;
                    shift[top - k] = (OpenLeds >> n & 1) != 0 && on[n];
                }
                shift[top - 16] = overheated;
                for(var k = 0; k < 96; k++)
                {
                    var n = 16 * d + 15 - k / 6;
                    var bit = 5 - k % 6;
                    shift[top - 24 - k] = (DotCorrection(n) >> bit & 1) != 0;
                }
            }
            Sout.Set(shift[192 * devices - 1]);
        }

        private void GsclkRising()
        {
            GsClocks++;
            if(counter >= 4096)
            {
                return;
            }
            counter++;
            if(counter == 1)
            {
                for(var n = 0; n < Channels; n++)
                {
                    if(gs[n] != 0)
                    {
                        onAt[n] = 1;
                        SetOutput(n, true);
                    }
                }
            }
            for(var n = 0; n < Channels; n++)
            {
                if(on[n] && (counter == gs[n] + 1 || counter >= 4096))
                {
                    onClocks[n] = counter - onAt[n];
                    SetOutput(n, false);
                }
                else if(counter == 1 && gs[n] == 0)
                {
                    onClocks[n] = 0;
                }
            }
            if(counter == 4096)
            {
                Cycles++;
            }
        }

        private void SetOutput(int n, bool value)
        {
            if(on[n] == value)
            {
                return;
            }
            on[n] = value;
            Connections[n].Set(value);
            UpdateXerr();
        }

        private void UpdateXerr()
        {
            var lod = false;
            for(var n = 0; n < Channels; n++)
            {
                lod |= on[n] && (OpenLeds >> n & 1) != 0;
            }
            Xerr.Set(!(lod || overheated));
        }

        // `width` bits from bit `low` (bit 0 = the last bit shifted in), MSB at the top
        private int Field(int low, int width)
        {
            var v = 0;
            for(var b = width - 1; b >= 0; b--)
            {
                v = (v << 1) | (shift[low + b] ? 1 : 0);
            }
            return v;
        }

        private readonly int devices;
        private readonly bool[] shift;
        private readonly int[] gs, dc, eeprom, onAt, onClocks;
        private readonly bool[] on;
        private int[] pendingGs;
        private readonly bool dcprgHigh;
        private bool sin, sclk, xlat, blank, gsclk, vprg, dcprg, overheated, afterDc, extraSclk, loadSid;
        private int counter;
    }
}
