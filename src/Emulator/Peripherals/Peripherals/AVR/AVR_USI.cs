//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// The ATtiny Universal Serial Interface: USICR (+0), USISR (+1), USIDR (+2), USIBR (+3). The shift register, the
    /// 4-bit counter (counter overflow: USIOIF) and the software strobes USICLK and USITC work as the datasheet
    /// describes; USITC toggles the USCK/SCL pin (<paramref name="clockPin"/>) through PINx. With an external clock
    /// (USICS1 set) the pin's edges shift (rising for USICS0 = 0) and, unless USICLK selects the USITC strobe,
    /// both edges count.
    /// <list type="bullet">
    /// <item>Three-wire mode (USIWM = 1): DO (<paramref name="outputPin"/>) shows the top bit of USIDR. SPI slaves are
    /// registered as on <see cref="AVR_SPI"/> (chip-select pin, or -1): the byte is exchanged at the first shift
    /// after USIDR is written and comes in bit by bit. With no slave selected the DI pin (<paramref name="inputPin"/>) is
    /// sampled.</item>
    /// <item>Two-wire modes (USIWM = 2, 3): start and stop conditions on SDA (<paramref name="inputPin"/>) and SCL set USISIF and
    /// USIPF, SDA is sampled; the data output to SDA is not modelled.</item>
    /// </list>
    /// Not modelled: Timer0 compare match as the clock (USICS = 1), holding SCL low. GPIO outputs: 0 start condition,
    /// 1 counter overflow.
    /// </summary>
    public class AVR_USI : AVR_SPIHost, IBytePeripheral, IKnownSize, INumberedGPIOOutput
    {
        public AVR_USI(IMachine machine, string clockPin = null, string inputPin = null, string outputPin = null) : base(machine)
        {
            pinNames = new[] { clockPin, inputPin, outputPin };
            Connections = new ReadOnlyDictionary<int, IGPIO>(new Dictionary<int, IGPIO> { { 0, new GPIO() }, { 1, new GPIO() } });
            Reset();
        }

        public long Size => 4;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public override void Reset()
        {
            usicr = usisr = usidr = usibr = 0;
            loaded = softwareCounts = false;
            incomingValid = false;
            shifts = 0;
            Update();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0: return (byte)(usicr & 0xFC);    // USICLK and USITC read 0
            case 1: return usisr;
            case 2: return usidr;
            case 3: return usibr;
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            ResolvePins();
            switch(offset)
            {
            case 0: WriteControl(value); break;
            case 1:
                usisr = (byte)((usisr & ~value & 0xE0) | (value & 0x0F));   // flags: write 1 to clear; the counter is loaded
                break;
            case 2:
                usidr = value;
                loaded = true;
                shifts = 0;
                incomingValid = false;
                break;
            default: break;
            }
            Update();
        }

        private int WireMode => (usicr >> 4) & 3;

        private bool ExternalClock => (usicr & 0x08) != 0;

        private void WriteControl(byte value)
        {
            usicr = (byte)(value & 0xFC);
            if((value & 0x0C) == 0x04)
            {
                this.Log(LogLevel.Warning, "the Timer0 compare match clock is not modelled");
            }
            var strobe = (value & 0x02) != 0;
            softwareCounts = ExternalClock && strobe;   // with an external clock USICLK selects what the counter counts
            if((value & 0x0C) == 0 && strobe)
            {
                Shift();    // USICLK with no clock source: shift and count
                Count();
            }
            if((value & 0x01) != 0)
            {
                if(softwareCounts)
                {
                    Count();
                }
                var (port, pin) = pins[0];
                // toggle PORTx; when the pin is an output its edge shifts the register
                port?.WriteByte(0, (byte)(1 << pin));
            }
        }

        private void OnClockPin(bool level)
        {
            if(WireMode != 0 && ExternalClock)
            {
                if(level == ((usicr & 0x04) == 0))
                {
                    Shift();
                }
                if(!softwareCounts)
                {
                    Count();
                }
            }
            Update();
        }

        private void OnDataPin(bool level)
        {
            if(WireMode < 2 || pins[0].Item1 == null || !pins[0].Item1.GetPinLevel(pins[0].Item2))
            {
                return;
            }
            usisr |= (byte)(level ? 0x20 : 0x80);   // SDA changes while SCL is high: stop (USIPF) or start (USISIF)
            Update();
        }

        private void Shift()
        {
            if(WireMode <= 1 && loaded && shifts == 0)
            {
                var slave = Selected();
                incomingValid = slave != null;
                if(slave != null)
                {
                    incoming = slave.Transmit(usidr);
                }
            }
            bool bit;
            if(incomingValid)
            {
                bit = (incoming & (0x80 >> shifts)) != 0;
            }
            else
            {
                var (port, pin) = pins[1];
                bit = port == null || port.GetPinLevel(pin);
            }
            usidr = (byte)((usidr << 1) | (bit ? 1 : 0));
            if(++shifts == 8)
            {
                shifts = 0;     // the next byte may be sent without loading USIDR
            }
        }

        private void Count()
        {
            var next = (usisr & 0x0F) + 1;
            if(next == 16)
            {
                usibr = usidr;
                usisr = (byte)((usisr & 0xF0) | 0x40);  // USIOIF
                return;
            }
            usisr = (byte)((usisr & 0xF0) | next);
        }

        private void Update()
        {
            var (port, pin) = pins[2];
            port?.SetOverride(pin, WireMode == 1, (usidr & 0x80) != 0, this);
            Connections[0].Set((usisr & usicr & 0x80) != 0);
            Connections[1].Set((usisr & usicr & 0x40) != 0);
        }

        private void ResolvePins()
        {
            if(resolved)
            {
                return;
            }
            resolved = true;
            for(var i = 0; i < 3; i++)
            {
                if(string.IsNullOrEmpty(pinNames[i]))
                {
                    continue;
                }
                var dot = pinNames[i].LastIndexOf('.');
                if(machine.TryGetByName("sysbus." + pinNames[i].Substring(0, dot), out AVR_Port port))
                {
                    pins[i] = (port, int.Parse(pinNames[i].Substring(dot + 1)));
                }
            }
            for(var i = 0; i < 2; i++)
            {
                var (port, pin) = pins[i];
                var clockLine = i == 0;
                if(port != null)
                {
                    port.PinChanged += (p, level) =>
                    {
                        if(p != pin)
                        {
                            return;
                        }
                        if(clockLine)
                        {
                            OnClockPin(level);
                        }
                        else
                        {
                            OnDataPin(level);
                        }
                    };
                }
            }
        }

        private readonly string[] pinNames;
        private readonly (AVR_Port, int)[] pins = new (AVR_Port, int)[3];
        private byte usicr, usisr, usidr, usibr, incoming;
        private int shifts;
        private bool loaded, incomingValid, resolved, softwareCounts;
    }
}
