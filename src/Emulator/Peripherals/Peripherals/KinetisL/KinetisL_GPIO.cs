//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    /// <summary>
    /// One Kinetis port: the PORT pin control and interrupts (region <c>port</c>, KL05 RM chapter 11) and its GPIO
    /// (region <c>gpio</c>, chapter 38; map the same region again at the FGPIO/IOPORT alias). Inputs 0-31 are the
    /// external pin levels; inputs 32-63 are the alternate-function outputs (e.g. a TPM channel) driving pin
    /// n - 32 while its MUX is 2 or more. Outputs 0-31 are the pin levels. A pin with the pull-up selected and
    /// nothing driving it reads 1.
    /// </summary>
    public class KinetisL_GPIO : BaseGPIOPort, IBusPeripheral
    {
        public KinetisL_GPIO(IMachine machine) : base(machine, NumberOfPins)
        {
            IRQ = new GPIO();
            DmaRequest = new GPIO();
            portRegisters = new DoubleWordRegisterCollection(this);
            gpioRegisters = new DoubleWordRegisterCollection(this);
            DefinePortRegisters();
            DefineGpioRegisters();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            portRegisters.Reset();
            gpioRegisters.Reset();
            // the external levels are inputs and survive a reset; everything the port itself holds does not
            dataOutput = 0;
            dataDirection = 0;
            interruptFlags = 0;
            Array.Clear(mux, 0, NumberOfPins);
            Array.Clear(interruptConfig, 0, NumberOfPins);
            Array.Clear(pullEnable, 0, NumberOfPins);
            Array.Clear(pullSelect, 0, NumberOfPins);
            Array.Clear(otherOptions, 0, NumberOfPins);
            Array.Clear(alternate, 0, NumberOfPins);
            Array.Clear(alternateDriven, 0, NumberOfPins);
            Array.Clear(levels, 0, NumberOfPins);
            for(var i = 0; i < NumberOfPins; i++)
            {
                levels[i] = ComputeLevel(i);
                Connections[i].Set(levels[i]);
            }
            IRQ.Unset();
        }

        public override void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < NumberOfPins)
            {
                external[number] = value;
                externalDriven[number] = true;
                UpdatePin(number);
            }
            else if(number >= NumberOfPins && number < 2 * NumberOfPins)
            {
                alternate[number - NumberOfPins] = value;
                alternateDriven[number - NumberOfPins] = true;
                UpdatePin(number - NumberOfPins);
            }
            else
            {
                this.Log(LogLevel.Warning, "Input {0} out of range", number);
            }
        }

        [ConnectionRegion("port")]
        public uint ReadDoubleWordFromPort(long offset)
        {
            return portRegisters.Read(offset);
        }

        [ConnectionRegion("port")]
        public void WriteDoubleWordToPort(long offset, uint value)
        {
            portRegisters.Write(offset, value);
        }

        [ConnectionRegion("gpio")]
        public uint ReadDoubleWordFromGpio(long offset)
        {
            return gpioRegisters.Read(offset);
        }

        [ConnectionRegion("gpio")]
        public void WriteDoubleWordToGpio(long offset, uint value)
        {
            gpioRegisters.Write(offset, value);
        }

        /// <summary>Pins with an interrupt flag (ISFR).</summary>
        public uint InterruptFlags => interruptFlags;

        public GPIO IRQ { get; }

        /// <summary>The port's DMA request: a pulse on each edge a pin's IRQC selects for DMA (1-3).</summary>
        public GPIO DmaRequest { get; }

        private bool ComputeLevel(int pin)
        {
            var mux = Mux(pin);
            if(mux == 1)
            {
                if(BitHelper.IsBitSet(dataDirection, (byte)pin))
                {
                    return BitHelper.IsBitSet(dataOutput, (byte)pin);
                }
            }
            else if(mux >= 2 && alternateDriven[pin])
            {
                return alternate[pin];
            }
            if(externalDriven[pin])
            {
                return external[pin];
            }
            // nothing drives the pin: the pull resistor decides (PE, PS)
            return pullEnable[pin] && pullSelect[pin];
        }

        private void UpdatePin(int pin)
        {
            var level = ComputeLevel(pin);
            var previous = levels[pin];
            levels[pin] = level;
            Connections[pin].Set(level);
            if(level != previous)
            {
                CheckInterrupt(pin, level, true);
            }
        }

        private void UpdateAllPins()
        {
            for(var i = 0; i < NumberOfPins; i++)
            {
                UpdatePin(i);
            }
        }

        private void CheckInterrupt(int pin, bool level, bool edge)
        {
            var config = interruptConfig[pin];
            if(edge && Mux(pin) != 0 && ((config == 1 && level) || (config == 2 && !level) || config == 3))
            {
                DmaRequest.Blink();
            }
            bool fire;
            switch(config)
            {
            case 8:  // logic 0
                fire = !level;
                break;
            case 9:  // rising edge
                fire = edge && level;
                break;
            case 10: // falling edge
                fire = edge && !level;
                break;
            case 11: // either edge
                fire = edge;
                break;
            case 12: // logic 1
                fire = level;
                break;
            default: // disabled or DMA requests (1-3)
                fire = false;
                break;
            }
            if(fire && Mux(pin) != 0)
            {
                interruptFlags |= 1u << pin;
                UpdateInterrupt();
            }
        }

        private void UpdateInterrupt()
        {
            IRQ.Set(interruptFlags != 0);
        }

        private int Mux(int pin) => (int)mux[pin];

        private void WritePinControl(int pin, uint value, uint mask)
        {
            if((mask & 0x0000_0002u) != 0)
            {
                pullEnable[pin] = (value & 0x2) != 0;
            }
            if((mask & 0x0000_0001u) != 0)
            {
                pullSelect[pin] = (value & 0x1) != 0;
            }
            if((mask & 0x0000_0700u) != 0)
            {
                mux[pin] = (value >> 8) & 0x7;
            }
            if((mask & 0x000F_0000u) != 0)
            {
                interruptConfig[pin] = (int)((value >> 16) & 0xF);
            }
            if((mask & 0x0000_0054u) != 0)
            {
                // SRE, PFE, DSE: electrical options, kept
                otherOptions[pin] = (otherOptions[pin] & ~(mask & 0x54u)) | (value & mask & 0x54u);
            }
            UpdatePin(pin);
            // level-sensitive configurations raise the flag while the level holds
            CheckInterrupt(pin, levels[pin], false);
        }

        private uint ReadPinControl(int pin)
        {
            return (pullSelect[pin] ? 1u : 0) | (pullEnable[pin] ? 2u : 0) | otherOptions[pin]
                | (mux[pin] << 8) | ((uint)interruptConfig[pin] << 16)
                | (BitHelper.IsBitSet(interruptFlags, (byte)pin) ? 1u << 24 : 0);
        }

        private void DefinePortRegisters()
        {
            for(var i = 0; i < NumberOfPins; i++)
            {
                var pin = i;
                portRegisters.DefineRegister(4 * pin)
                    .WithValueField(0, 32, valueProviderCallback: _ => ReadPinControl(pin), writeCallback: (_, val) =>
                    {
                        if(((uint)val & (1u << 24)) != 0)
                        {
                            interruptFlags &= ~(1u << pin);
                            UpdateInterrupt();
                        }
                        WritePinControl(pin, (uint)val, 0x000F_0757u);
                    }, name: "PCR" + pin);
            }
            // global pin control: GPWD (15:0) goes to the PCRs selected by GPWE (31:16)
            portRegisters.DefineRegister(0x80)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) => GlobalPinControl(0, (uint)val), name: "GPCLR");
            portRegisters.DefineRegister(0x84)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) => GlobalPinControl(16, (uint)val), name: "GPCHR");
            portRegisters.DefineRegister(0xA0)
                .WithValueField(0, 32, valueProviderCallback: _ => interruptFlags, writeCallback: (_, val) =>
                {
                    interruptFlags &= ~(uint)val;
                    UpdateInterrupt();
                    // level configurations set the flag again while the level holds
                    for(var i = 0; i < NumberOfPins; i++)
                    {
                        CheckInterrupt(i, levels[i], false);
                    }
                }, name: "ISFR");
        }

        private void GlobalPinControl(int firstPin, uint value)
        {
            var data = value & 0xFFFF;
            var enables = value >> 16;
            for(var i = 0; i < 16; i++)
            {
                if((enables & (1u << i)) != 0)
                {
                    WritePinControl(firstPin + i, data, 0x0757u);
                }
            }
        }

        private void DefineGpioRegisters()
        {
            gpioRegisters.DefineRegister(0x00)
                .WithValueField(0, 32, valueProviderCallback: _ => dataOutput, writeCallback: (_, val) => SetOutput((uint)val), name: "PDOR");
            gpioRegisters.DefineRegister(0x04)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) => SetOutput(dataOutput | (uint)val), name: "PSOR");
            gpioRegisters.DefineRegister(0x08)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) => SetOutput(dataOutput & ~(uint)val), name: "PCOR");
            gpioRegisters.DefineRegister(0x0C)
                .WithValueField(0, 32, FieldMode.Write, writeCallback: (_, val) => SetOutput(dataOutput ^ (uint)val), name: "PTOR");
            gpioRegisters.DefineRegister(0x10)
                .WithValueField(0, 32, FieldMode.Read, valueProviderCallback: _ =>
                {
                    uint result = 0;
                    for(var i = 0; i < NumberOfPins; i++)
                    {
                        // the digital input is disabled in the analog (MUX 0) state
                        if(levels[i] && Mux(i) != 0)
                        {
                            result |= 1u << i;
                        }
                    }
                    return result;
                }, name: "PDIR");
            gpioRegisters.DefineRegister(0x14)
                .WithValueField(0, 32, valueProviderCallback: _ => dataDirection, writeCallback: (_, val) =>
                {
                    dataDirection = (uint)val;
                    UpdateAllPins();
                }, name: "PDDR");
        }

        private void SetOutput(uint value)
        {
            var changed = dataOutput ^ value;
            dataOutput = value;
            for(var i = 0; i < NumberOfPins; i++)
            {
                if((changed & (1u << i)) != 0)
                {
                    UpdatePin(i);
                }
            }
        }

        private uint dataOutput;
        private uint dataDirection;
        private uint interruptFlags;

        private readonly uint[] mux = new uint[NumberOfPins];
        private readonly int[] interruptConfig = new int[NumberOfPins];
        private readonly bool[] pullEnable = new bool[NumberOfPins];
        private readonly bool[] pullSelect = new bool[NumberOfPins];
        private readonly uint[] otherOptions = new uint[NumberOfPins];
        private readonly bool[] external = new bool[NumberOfPins];
        private readonly bool[] externalDriven = new bool[NumberOfPins];
        private readonly bool[] alternate = new bool[NumberOfPins];
        private readonly bool[] alternateDriven = new bool[NumberOfPins];
        private readonly bool[] levels = new bool[NumberOfPins];

        private readonly DoubleWordRegisterCollection portRegisters;
        private readonly DoubleWordRegisterCollection gpioRegisters;

        private const int NumberOfPins = 32;
    }
}
