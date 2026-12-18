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

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The pin side shared by the register-based I/O expanders (PCA9555 family, AW9523, SX1509, CH422G): GPIO outputs
    /// 0..N-1 carry each pin's level, outputs N.. are the chip's extra lines (INT ...). GPIO inputs 0..N-1: an external
    /// part drives pin n; input N+n releases pin n (as the AVR ports and <see cref="MCP23017"/> do).
    /// A pin's level: what the chip drives (<see cref="Drive"/> +1 / -1), else what drives it from outside, else its
    /// pull resistor (<see cref="Pull"/>), else <see cref="FloatingLevel"/>. An external driver fighting a driven
    /// output loses (the output wins), as in <see cref="MCP23017"/>.
    /// </summary>
    public abstract class ExpanderPins : INumberedGPIOOutput, IGPIOReceiver, IPinDriveSource,
        IRegisterablePeripheral<IGPIOReceiver, NumberRegistrationPoint<int>>, IRegisterablePeripheral<IGPIOSender, NumberRegistrationPoint<int>>
    {
        protected ExpanderPins(IMachine machine, int pinCount, int extraOutputs)
        {
            this.machine = machine;
            PinCount = pinCount;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < pinCount + extraOutputs; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            external = new bool?[pinCount];
            toggles = new int[pinCount];
        }

        public int PinCount { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public event Action DriveChanged;

        /// <summary>Level read from a pin that nothing drives and that has no pull resistor (real pins float).</summary>
        public bool FloatingLevel
        {
            get => floatingLevel;
            set
            {
                floatingLevel = value;
                UpdatePins();
            }
        }

        public abstract void Reset();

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

        public virtual void OnGPIO(int number, bool value)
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
            UpdatePins();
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

        /// <summary>+1 when the chip drives the pin high, -1 low, 0 when it does not drive it.</summary>
        public int PinDrive(int pin)
        {
            return pin >= 0 && pin < PinCount ? Drive(pin) : 0;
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

        /// <summary>The pins as text, pin 0 first: '1'/'0' driven by the chip, 'H'/'L' not driven by it.</summary>
        public string Pins => new string(Enumerable.Range(0, PinCount).Select(i =>
            Drive(i) != 0 ? ((levels >> i & 1) != 0 ? '1' : '0') : ((levels >> i & 1) != 0 ? 'H' : 'L')).ToArray());

        /// <summary>+1 the chip drives the pin high, -1 low, 0 not at all (input, open drain released ...).</summary>
        protected abstract int Drive(int pin);

        /// <summary>+1 pull-up, -1 pull-down, 0 none.</summary>
        protected virtual int Pull(int pin) => 0;

        /// <summary>Called after the pin levels were recomputed; <paramref name="changed"/> has a bit per pin that changed.</summary>
        protected virtual void OnPinsChanged(int changed)
        {
        }

        protected GPIO Extra(int index) => (GPIO)Connections[PinCount + index];

        /// <summary>Forget external drivers and toggle counts (power-on), then recompute the pins.</summary>
        protected void ResetPins()
        {
            for(var i = 0; i < PinCount; i++)
            {
                external[i] = null;
                toggles[i] = 0;
            }
            levels = Compute();
            lastDrive = DriveMask();
            for(var i = 0; i < PinCount; i++)
            {
                Connections[i].Set((levels & (1 << i)) != 0);
            }
        }

        /// <summary>Recompute the pin levels after a register or an external driver changed.</summary>
        protected void UpdatePins()
        {
            var now = Compute();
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
            OnPinsChanged(changed);
        }

        private int Compute()
        {
            var l = 0;
            for(var i = 0; i < PinCount; i++)
            {
                var d = Drive(i);
                bool level;
                if(d != 0)
                {
                    level = d > 0;
                }
                else if(external[i].HasValue)
                {
                    level = external[i].Value;
                }
                else
                {
                    var p = Pull(i);
                    level = p != 0 ? p > 0 : floatingLevel;
                }
                if(level)
                {
                    l |= 1 << i;
                }
            }
            return l;
        }

        private long DriveMask()
        {
            long m = 0;
            for(var i = 0; i < PinCount; i++)
            {
                m |= (long)(Drive(i) + 1) << (2 * i);
            }
            return m;
        }

        protected readonly IMachine machine;
        private readonly bool?[] external;
        private readonly int[] toggles;
        private int levels;
        private long lastDrive;
        private bool floatingLevel;
    }
}
