//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Microchip MCP23017 16-bit I/O expander (I2C, 0x20-0x27 by A2..A0), or with <c>chip: "MCP23008"</c> its 8-bit
    /// sibling (same addresses). From the data sheets DS20001952C (MCP23017) and DS20001919F (MCP23008):
    /// <list type="bullet">
    /// <item>Registers IODIR (POR 0xFF), IPOL, GPINTEN, DEFVAL, INTCON, IOCON, GPPU, INTF, INTCAP, GPIO, OLAT per port.
    /// IOCON.BANK = 0 (POR): A/B registers paired at 0x00-0x15; BANK = 1: port A at 0x00-0x0A, port B at 0x10-0x1A
    /// (the new map applies from the next byte). The MCP23008 has port A's map at 0x00-0x0A and no BANK/MIRROR.</item>
    /// <item>The first written byte sets the address pointer. IOCON.SEQOP = 0: the pointer increments after each data
    /// byte and rolls over to 0x00 after the last register; SEQOP = 1 (byte mode): it stays, except that with BANK = 0
    /// it toggles between the A/B registers of a pair.</item>
    /// <item>GPIO reads the pins (input pins inverted where IPOL is set); writing GPIO writes OLAT; OLAT reads the latch.
    /// GPPU: 100 kOhm pull-ups on input pins.</item>
    /// <item>Interrupt-on-change for input pins enabled in GPINTEN: against DEFVAL (INTCON = 1, the condition lasts
    /// while the pin differs) or against the previous value (INTCON = 0). The first event of a port sets INTF and
    /// copies the port into INTCAP; further events wait until the interrupt is cleared by reading that port's GPIO
    /// or INTCAP. INTF is read-only. INTA follows port A, INTB port B, both are OR-ed when IOCON.MIRROR = 1;
    /// IOCON.ODR = open drain (active low), else IOCON.INTPOL sets the active level.</item>
    /// </list>
    /// Pins as GPIOs: outputs 0..N-1 carry each pin's level (an output's latch, else what drives it, else its pull-up,
    /// else <see cref="FloatingLevel"/>) - connect LEDs, logic inputs, other parts. Output N is INTA, N+1 INTB (also
    /// the <see cref="INTA"/> / <see cref="INTB"/> properties). GPIO inputs 0..N-1: an external part drives pin n;
    /// input N+n releases pin n (as the AVR ports do). <see cref="PinDrive"/> tells which pins the chip drives.
    /// Not modelled / assumed (no source states it): an open-drain INT pin that is not active reads high (the pull-up
    /// every breakout has); INTCAP holds the pin levels without IPOL; with BANK = 1 and SEQOP = 0 the pointer counts
    /// through the unused addresses 0x0B-0x0F (they read 0) and rolls over after 0x1A; an external driver fighting
    /// an output pin loses (the output latch wins). The SPI siblings MCP23S17 / MCP23S08 are <see cref="MCP23S17"/>,
    /// which derives from this class (same registers, the SPI opcode and IOCON.HAEN on top).
    /// </summary>
    public class MCP23017 : II2CPeripheral, INumberedGPIOOutput, IGPIOReceiver, IPinDriveSource,
        IRegisterablePeripheral<IGPIOReceiver, NumberRegistrationPoint<int>>, IRegisterablePeripheral<IGPIOSender, NumberRegistrationPoint<int>>
    {
        public MCP23017(IMachine machine, string chip = "MCP23017") : this(machine, chip, "MCP23017", "MCP23008")
        {
        }

        /// <summary>For the SPI siblings: <paramref name="chip16"/> has two ports, <paramref name="chip8"/> one.</summary>
        protected MCP23017(IMachine machine, string chip, string chip16, string chip8)
        {
            this.machine = machine;
            Chip = chip.ToUpperInvariant();
            if(Chip != chip16 && Chip != chip8)
            {
                throw new Exceptions.ConstructionException($"unknown chip {chip}: {chip16} or {chip8}");
            }
            Ports = Chip == chip16 ? 2 : 1;
            PinCount = 8 * Ports;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < PinCount + 2; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            external = new bool?[PinCount];
            toggles = new int[PinCount];
            Reset();
        }

        public string Chip { get; }

        public int PinCount { get; }

        public int Ports { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Interrupt output A (the MCP23008's INT).</summary>
        public GPIO INTA => (GPIO)Connections[PinCount];

        public GPIO INTB => (GPIO)Connections[PinCount + 1];

        public event Action DriveChanged;

        /// <summary>Level read from an input pin that nothing drives and that has no pull-up (real pins float).</summary>
        public bool FloatingLevel
        {
            get => floatingLevel;
            set
            {
                floatingLevel = value;
                Update();
            }
        }

        public void Register(IGPIOReceiver peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(IGPIOReceiver peripheral)
        {
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        public void Register(IGPIOSender peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(IGPIOSender peripheral)
        {
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        public virtual void Reset()
        {
            for(var p = 0; p < 2; p++)
            {
                iodir[p] = 0xFF;
                ipol[p] = gpinten[p] = defval[p] = intcon[p] = gppu[p] = intf[p] = intcap[p] = olat[p] = 0;
                reference[p] = 0;
            }
            iocon = 0;
            pointer = 0;
            for(var i = 0; i < PinCount; i++)
            {
                external[i] = null;
                toggles[i] = 0;
            }
            levels = ComputeLevels();
            lastDrive = DriveMask();
            for(var i = 0; i < PinCount; i++)
            {
                Connections[i].Set((levels & (1 << i)) != 0);
            }
            UpdateInterruptPins();
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(pointer, data[i]);
                pointer = NextPointer(pointer);
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(pointer);
                pointer = NextPointer(pointer);
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < PinCount)
            {
                external[number] = value;
            }
            else if(number >= PinCount && number < 2 * PinCount)
            {
                external[number - PinCount] = null;
            }
            else
            {
                return;
            }
            Update();
        }

        /// <summary>Drive pin <paramref name="pin"/> from outside (true = high), e.g. a button to ground.</summary>
        public void SetInput(int pin, bool level)
        {
            OnGPIO(pin, level);
        }

        /// <summary>Stop driving pin <paramref name="pin"/> from outside.</summary>
        public void ReleaseInput(int pin)
        {
            OnGPIO(pin + PinCount, false);
        }

        /// <summary>+1 when the chip drives the pin high (output, latch 1), -1 low, 0 when it is an input.</summary>
        public int PinDrive(int pin)
        {
            if(pin < 0 || pin >= PinCount || IsInput(pin))
            {
                return 0;
            }
            return Latch(pin) ? 1 : -1;
        }

        /// <summary>The level of pin <paramref name="pin"/> (0/1).</summary>
        public int Level(int pin)
        {
            return pin >= 0 && pin < PinCount && (levels & (1 << pin)) != 0 ? 1 : 0;
        }

        /// <summary>How many times pin <paramref name="pin"/> changed level since reset.</summary>
        public int Toggles(int pin)
        {
            return pin >= 0 && pin < PinCount ? toggles[pin] : 0;
        }

        /// <summary>All pin levels, pin 0 in bit 0.</summary>
        public int Levels => levels;

        /// <summary>The pins as text, pin 0 first: '1'/'0' outputs, 'H'/'L' inputs.</summary>
        public string Pins
        {
            get
            {
                return new string(Enumerable.Range(0, PinCount).Select(i =>
                    IsInput(i) ? ((levels >> i & 1) != 0 ? 'H' : 'L') : ((levels >> i & 1) != 0 ? '1' : '0')).ToArray());
            }
        }

        public bool InterruptA => intf[0] != 0 || (Mirror && intf[1] != 0);

        public bool InterruptB => Ports > 1 && (intf[1] != 0 || (Mirror && intf[0] != 0));

        /// <summary>Register value by name and port, e.g. "IODIR" 0, "IOCON" (bank-independent view).</summary>
        public int RegisterValue(string name, int port = 0)
        {
            var i = Array.IndexOf(RegisterNames, name.ToUpperInvariant());
            return i < 0 || port < 0 || port >= Ports ? -1 : Get(i, port);
        }

        protected byte IoconValue => iocon;

        private bool Bank => Ports > 1 && (iocon & 0x80) != 0;

        private bool Mirror => Ports > 1 && (iocon & 0x40) != 0;

        private bool SeqOp => (iocon & 0x20) != 0;

        private bool IsInput(int pin) => (iodir[pin >> 3] & (1 << (pin & 7))) != 0;

        private bool Latch(int pin) => (olat[pin >> 3] & (1 << (pin & 7))) != 0;

        // (register index 0..10, port) of an address, or (-1, 0)
        private (int, int) Decode(int address)
        {
            if(Ports == 1)
            {
                return address <= 0x0A ? (address, 0) : (-1, 0);
            }
            if(!Bank)
            {
                return address <= 0x15 ? (address >> 1, address & 1) : (-1, 0);
            }
            var reg = address & 0x0F;
            var port = address >> 4;
            return reg <= 0x0A && port <= 1 ? (reg, port) : (-1, 0);
        }

        protected byte NextPointer(byte p)
        {
            if(SeqOp)
            {
                // byte mode: stays; with BANK = 0 it toggles within an A/B pair
                return Ports > 1 && !Bank && p <= 0x15 ? (byte)(p ^ 1) : p;
            }
            var last = Ports == 1 ? 0x0A : Bank ? 0x1A : 0x15;
            return p >= last ? (byte)0 : (byte)(p + 1);
        }

        private int Get(int reg, int port)
        {
            switch(reg)
            {
            case IODIR: return iodir[port];
            case IPOL: return ipol[port];
            case GPINTEN: return gpinten[port];
            case DEFVAL: return defval[port];
            case INTCON: return intcon[port];
            case IOCON: return iocon;
            case GPPU: return gppu[port];
            case INTF: return intf[port];
            case INTCAP: return intcap[port];
            case GPIOREG:
            {
                var pins = (levels >> (8 * port)) & 0xFF;
                return pins ^ (ipol[port] & iodir[port]);
            }
            case OLAT: return olat[port];
            default: return 0;
            }
        }

        protected byte ReadRegister(byte address)
        {
            var (reg, port) = Decode(address);
            if(reg < 0)
            {
                return 0;
            }
            var value = (byte)Get(reg, port);
            if(reg == GPIOREG || reg == INTCAP)
            {
                ClearInterrupt(port);
            }
            return value;
        }

        protected void WriteRegister(byte address, byte value)
        {
            var (reg, port) = Decode(address);
            if(reg < 0)
            {
                this.Log(LogLevel.Debug, "write 0x{0:X2} to unused address 0x{1:X2}", value, address);
                return;
            }
            switch(reg)
            {
            case IODIR: iodir[port] = value; break;
            case IPOL: ipol[port] = value; break;
            case GPINTEN:
            {
                // compare-to-previous starts from the level the pin has now
                var newly = (byte)(value & ~gpinten[port]);
                var now = (byte)(levels >> (8 * port));
                reference[port] = (byte)((reference[port] & ~newly) | (now & newly));
                gpinten[port] = value;
                break;
            }
            case DEFVAL: defval[port] = value; break;
            case INTCON: intcon[port] = value; break;
            case IOCON: iocon = (byte)(value & (Ports > 1 ? 0xFE : 0x3E)); break;
            case GPPU: gppu[port] = value; break;
            case INTF: break;     // read-only
            case INTCAP: break;   // read-only
            case GPIOREG: olat[port] = value; break;
            case OLAT: olat[port] = value; break;
            }
            Update();
        }

        private int ComputeLevels()
        {
            var l = 0;
            for(var i = 0; i < PinCount; i++)
            {
                bool level;
                if(!IsInput(i))
                {
                    level = Latch(i);
                }
                else if(external[i].HasValue)
                {
                    level = external[i].Value;
                }
                else if((gppu[i >> 3] & (1 << (i & 7))) != 0)
                {
                    level = true;
                }
                else
                {
                    level = floatingLevel;
                }
                if(level)
                {
                    l |= 1 << i;
                }
            }
            return l;
        }

        private int DriveMask()
        {
            var m = 0;
            for(var i = 0; i < PinCount; i++)
            {
                m |= (PinDrive(i) + 1) << (2 * i);
            }
            return m;
        }

        private void Update()
        {
            var now = ComputeLevels();
            var changed = now ^ levels;
            levels = now;
            for(var i = 0; i < PinCount; i++)
            {
                if((changed & (1 << i)) != 0)
                {
                    toggles[i]++;
                    Connections[i].Set((now & (1 << i)) != 0);
                }
            }
            var drive = DriveMask();
            if(drive != lastDrive)
            {
                lastDrive = drive;
                DriveChanged?.Invoke();
            }
            for(var p = 0; p < Ports; p++)
            {
                EvaluateInterrupt(p);
            }
            UpdateInterruptPins();
        }

        private void EvaluateInterrupt(int port)
        {
            if(intf[port] != 0)
            {
                return;     // pending: later events wait until it is cleared
            }
            var pins = (byte)(levels >> (8 * port));
            var enabled = (byte)(gpinten[port] & iodir[port]);
            var vsDefault = (byte)((pins ^ defval[port]) & intcon[port]);
            var vsPrevious = (byte)((pins ^ reference[port]) & ~intcon[port]);
            var cause = (byte)((vsDefault | vsPrevious) & enabled);
            if(cause == 0)
            {
                return;
            }
            intf[port] = cause;
            intcap[port] = pins;
            // compare-to-previous: the new reference is the level that caused the interrupt
            reference[port] = (byte)((reference[port] & ~(cause & ~intcon[port])) | (pins & cause & ~intcon[port]));
        }

        private void ClearInterrupt(int port)
        {
            if(intf[port] == 0)
            {
                return;
            }
            intf[port] = 0;
            var pins = (byte)(levels >> (8 * port));
            var prev = (byte)~intcon[port];
            reference[port] = (byte)((reference[port] & ~prev) | (pins & prev));
            // a DEFVAL mismatch that still exists interrupts again at once
            EvaluateInterrupt(port);
            UpdateInterruptPins();
        }

        private void UpdateInterruptPins()
        {
            SetIntPin(INTA, InterruptA);
            SetIntPin(INTB, InterruptB);
        }

        private void SetIntPin(GPIO pin, bool active)
        {
            bool level;
            if((iocon & 0x04) != 0)
            {
                level = !active;    // open drain: pulled low when active, released (pull-up) otherwise
            }
            else
            {
                level = (iocon & 0x02) != 0 ? active : !active;
            }
            pin.Set(level);
        }

        private const int IODIR = 0, IPOL = 1, GPINTEN = 2, DEFVAL = 3, INTCON = 4, IOCON = 5, GPPU = 6, INTF = 7, INTCAP = 8,
            GPIOREG = 9, OLAT = 10;
        private static readonly string[] RegisterNames =
            { "IODIR", "IPOL", "GPINTEN", "DEFVAL", "INTCON", "IOCON", "GPPU", "INTF", "INTCAP", "GPIO", "OLAT" };

        private readonly IMachine machine;
        private readonly byte[] iodir = new byte[2], ipol = new byte[2], gpinten = new byte[2], defval = new byte[2],
            intcon = new byte[2], gppu = new byte[2], intf = new byte[2], intcap = new byte[2], olat = new byte[2],
            reference = new byte[2];
        private readonly bool?[] external;
        private readonly int[] toggles;
        private byte iocon;
        private byte pointer;
        private int levels;
        private int lastDrive;
        private bool floatingLevel;
    }
}
