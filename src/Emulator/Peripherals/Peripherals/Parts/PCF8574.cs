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
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// NXP / TI PCF8574 remote 8-bit quasi-bidirectional I/O expander (I2C 0x20-0x27 by A2..A0); <c>chip: "PCF8574A"</c>
    /// is the same part at 0x38-0x3F (the address is the registration). From the NXP data sheet (PCF8574/74A rev. 5)
    /// and the TI data sheet (SCPS068K):
    /// <list type="bullet">
    /// <item>No registers: every byte written goes to the port latch (P0 = bit 0), a later byte overwrites it; every byte
    /// read returns the levels of P7..P0 as they are now. At power-on the latch is all 1s.</item>
    /// <item>A 0 in the latch turns the strong pull-down on (the pin is low whatever drives it); a 1 leaves only the weak
    /// 100 uA current source to VCC, so the pin reads high unless something outside pulls it low (an input).</item>
    /// <item>INT (open drain, active low) is activated by any edge on the port and is reset when the port returns to
    /// the state it had at the last reset, or when the port is read or written. At power-on the reference state is
    /// all high, so a pin held low then makes INT active.</item>
    /// </list>
    /// Pins as GPIOs: outputs 0-7 carry each pin's level (LEDs to VCC are lit while the pin is low: use LED
    /// <c>invert: true</c>); output 8 is INT (also <see cref="INT"/>; not active = high, the pull-up every board has).
    /// GPIO inputs 0-7: an external part drives pin n; input 8+n releases it. <see cref="PinDrive"/> is -1 where the
    /// latch is 0, else 0 (only the weak pull-up). Assumed (no source gives it): the short strong pull-up pulse after
    /// writing a 1 is not modelled (levels change at once), and an external high cannot win over a latch 0.
    /// The TI data sheet says extra written bytes are ignored; the NXP one (followed here) says each one is output.
    /// </summary>
    public class PCF8574 : II2CPeripheral, INumberedGPIOOutput, IGPIOReceiver, IPinDriveSource,
        IRegisterablePeripheral<IGPIOReceiver, NumberRegistrationPoint<int>>, IRegisterablePeripheral<IGPIOSender, NumberRegistrationPoint<int>>
    {
        public PCF8574(IMachine machine, string chip = "PCF8574")
        {
            this.machine = machine;
            Chip = chip.ToUpperInvariant();
            if(Chip != "PCF8574" && Chip != "PCF8574A")
            {
                throw new Exceptions.ConstructionException($"unknown chip {chip}: PCF8574 or PCF8574A");
            }
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 9; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public string Chip { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>The interrupt output (open drain, low while active).</summary>
        public GPIO INT => (GPIO)Connections[8];

        public event Action DriveChanged;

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

        public void Reset()
        {
            latch = 0xFF;
            reference = 0xFF;
            for(var i = 0; i < 8; i++)
            {
                external[i] = null;
                toggles[i] = 0;
            }
            BytesWritten = BytesRead = Interrupts = 0;
            levels = ComputeLevels();
            for(var i = 0; i < 8; i++)
            {
                Connections[i].Set((levels & (1 << i)) != 0);
            }
            interruptActive = false;
            UpdateInterrupt();
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            foreach(var b in data)
            {
                BytesWritten++;
                latch = b;
                Update(false);
                reference = levels;     // a write resets the interrupt circuit
            }
            UpdateInterrupt();
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                BytesRead++;
                r[i] = levels;
                reference = levels;     // a read resets the interrupt circuit
            }
            UpdateInterrupt();
            return r;
        }

        public void FinishTransmission()
        {
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < 8)
            {
                external[number] = value;
            }
            else if(number >= 8 && number < 16)
            {
                external[number - 8] = null;
            }
            else
            {
                return;
            }
            Update(true);
        }

        /// <summary>Drive pin <paramref name="pin"/> from outside (true = high), e.g. a button to ground.</summary>
        public void SetInput(int pin, bool level)
        {
            OnGPIO(pin, level);
        }

        /// <summary>Stop driving pin <paramref name="pin"/> from outside.</summary>
        public void ReleaseInput(int pin)
        {
            OnGPIO(pin + 8, false);
        }

        public int PinDrive(int pin)
        {
            return pin >= 0 && pin < 8 && (latch & (1 << pin)) == 0 ? -1 : 0;
        }

        /// <summary>The port latch as last written.</summary>
        public byte Port => latch;

        /// <summary>The pin levels, P0 in bit 0.</summary>
        public byte Levels => levels;

        public int Level(int pin) => pin >= 0 && pin < 8 && (levels & (1 << pin)) != 0 ? 1 : 0;

        /// <summary>How many times pin <paramref name="pin"/> changed level since reset.</summary>
        public int Toggles(int pin) => pin >= 0 && pin < 8 ? toggles[pin] : 0;

        /// <summary>The pins as text, P0 first: '0' latched low, 'H'/'L' released pins (weak pull-up or driven).</summary>
        public string Pins => new string(Enumerable.Range(0, 8).Select(i =>
            (latch & (1 << i)) == 0 ? '0' : (levels & (1 << i)) != 0 ? 'H' : 'L').ToArray());

        public bool InterruptActive => interruptActive;

        /// <summary>How many times INT became active.</summary>
        public int Interrupts { get; private set; }

        public int BytesWritten { get; private set; }

        public int BytesRead { get; private set; }

        private byte ComputeLevels()
        {
            var l = 0;
            for(var i = 0; i < 8; i++)
            {
                if((latch & (1 << i)) != 0 && (external[i] ?? true))
                {
                    l |= 1 << i;
                }
            }
            return (byte)l;
        }

        private void Update(bool evaluateInterrupt)
        {
            var now = ComputeLevels();
            var changed = now ^ levels;
            levels = now;
            for(var i = 0; i < 8; i++)
            {
                if((changed & (1 << i)) != 0)
                {
                    toggles[i]++;
                    Connections[i].Set((now & (1 << i)) != 0);
                }
            }
            if(latch != lastLatch)
            {
                lastLatch = latch;
                DriveChanged?.Invoke();
            }
            if(evaluateInterrupt)
            {
                UpdateInterrupt();
            }
        }

        private void UpdateInterrupt()
        {
            var active = levels != reference;
            if(active && !interruptActive)
            {
                Interrupts++;
            }
            interruptActive = active;
            INT.Set(!active);
        }

        private readonly IMachine machine;
        private readonly bool?[] external = new bool?[8];
        private readonly int[] toggles = new int[8];
        private byte latch = 0xFF;
        private byte lastLatch = 0xFF;
        private byte levels;
        private byte reference;
        private bool interruptActive;
    }
}
