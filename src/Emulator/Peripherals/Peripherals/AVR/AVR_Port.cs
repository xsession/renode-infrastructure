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
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// Classic megaAVR I/O port: PINx (+0), DDRx (+1), PORTx (+2). Writing 1 to a PINx bit toggles PORTx.
    /// <list type="bullet">
    /// <item>GPIO outputs 0-7: the pin is driven high (output high, or an override such as a timer OCnx
    /// output high). Connect LEDs, logic inputs and the like here.</item>
    /// <item>GPIO outputs 8-15: the bus view of the pin for open-drain devices (1-Wire, DHT, buttons): low
    /// only while the MCU drives it low.</item>
    /// <item>GPIO inputs 0-7: an external device drives the pin (true = high, false = low). Input 8+n releases
    /// pin n (high impedance: it reads its pull-up, or <see cref="FloatingLevel"/>).</item>
    /// </list>
    /// With <paramref name="pullUpRegister"/> (ATtiny4/5/9/10/20/40/102/104/441/841/828/1634) the pull-ups come from the PUEx
    /// register (alias "PUE"), whatever the direction, and PORTx does not control them.
    /// <see cref="PinChanged"/> reports changes of the pin level as the PINx register reads it.
    /// </summary>
    public class AVR_Port : IBytePeripheral, IKnownSize, INumberedGPIOOutput, IGPIOReceiver, IPinDriveSource, IAVRRegisterAliasOwner,
        IRegisterablePeripheral<IGPIOReceiver, NumberRegistrationPoint<int>>, IRegisterablePeripheral<IGPIOSender, NumberRegistrationPoint<int>>
    {
        public AVR_Port(IMachine machine, int width = 8, bool pullUpRegister = false)
        {
            this.pullUpRegister = pullUpRegister;
            this.machine = machine;
            this.width = width;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 16; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public virtual long Size => 3;

        // pin devices (LEDs, buttons, sensors) can be registered at their pin: "led: Miscellaneous.LED @ portb 5"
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

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>(pin, level): the level read in PINx changed.</summary>
        public event Action<int, bool> PinChanged;

        /// <summary>A pin's drive (direction, output level or override) changed: see <see cref="PinDrive"/>.</summary>
        public event Action DriveChanged;

        /// <summary>+1 when the MCU drives the pin high, -1 low, 0 when it does not drive it.</summary>
        public int PinDrive(int pin)
        {
            var d = pin >= 0 && pin < width ? Drive(pin) : null;
            return d == true ? 1 : d == false ? -1 : 0;
        }

        /// <summary>MCUCR.PUD: all pull-ups disabled.</summary>
        public bool PullUpsDisabled
        {
            get => pullUpsDisabled;
            set
            {
                pullUpsDisabled = value;
                Update();
            }
        }

        /// <summary>Level read from an undriven input without pull-up (real pins float).</summary>
        public bool FloatingLevel { get; set; }

        public byte Ddr => ddr;
        public byte PortRegister => port;

        public virtual void Reset()
        {
            ddr = port = pue = 0;
            for(var i = 0; i < 8; i++)
            {
                external[i] = null;
                overrideEnabled[i] = false;
                overrideLevel[i] = false;
                overrideClaims[i].Clear();
            }
            pullUpsDisabled = false;
            lastLevels = 0;
            lastDriveHigh = 0;
            lastPullsLow = 0;
            Update(force: true);
        }

        public virtual byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0: return Levels();
            case 1: return ddr;
            case 2: return port;
            default: return 0;
            }
        }

        public virtual void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0: port ^= Mask(value); break;
            case 1: ddr = Mask(value); break;
            case 2: port = Mask(value); break;
            default: return;
            }
            Update();
        }

        public byte ReadAlias(string register)
        {
            return register == "PUE" ? pue : (byte)0;
        }

        public void WriteAlias(string register, byte value)
        {
            if(register == "PUE")
            {
                pue = Mask(value);
                Update();
            }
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
            Update();
        }

        /// <summary>Drive pin `pin` from outside (true = high).</summary>
        public void SetInput(int pin, bool level)
        {
            OnGPIO(pin, level);
        }

        /// <summary>Stop driving pin `pin` from outside.</summary>
        public void ReleaseInput(int pin)
        {
            OnGPIO(pin + 8, false);
        }

        public virtual bool GetPinLevel(int pin)
        {
            return (Levels() & (1 << pin)) != 0;
        }

        /// <summary>A peripheral (timer OCnx output, ...) takes over the pin while `enabled` (and DDR is set). Several
        /// peripherals may claim one pin (ATmega2560 PB7 is OC0A and OC1C): the most recent enabled claim wins.</summary>
        public void SetOverride(int pin, bool enabled, bool level, object owner = null)
        {
            if(pin < 0 || pin >= 8)
            {
                return;
            }
            var claims = overrideClaims[pin];
            owner = owner ?? this;
            var index = claims.FindIndex(c => ReferenceEquals(c.Item1, owner));
            if(index >= 0)
            {
                if(enabled && claims[index].Item2 == level && index == claims.Count - 1)
                {
                    return;
                }
                claims.RemoveAt(index);
            }
            else if(!enabled)
            {
                return;
            }
            if(enabled)
            {
                claims.Add((owner, level));
            }
            overrideEnabled[pin] = claims.Count > 0;
            overrideLevel[pin] = claims.Count > 0 && claims[claims.Count - 1].Item2;
            Update();
        }

        /// <summary>What drives the pin from outside: true high, false low, null nothing.</summary>
        protected bool? External(int pin) => external[pin];

        protected byte Mask(byte value) => (byte)(value & ((1 << width) - 1));

        protected virtual bool PullUp(int i) => pullUpRegister
            ? (pue & (1 << i)) != 0
            : !pullUpsDisabled && (ddr & (1 << i)) == 0 && (port & (1 << i)) != 0;

        // what the MCU drives: 1 = high, 0 = low, null = not driving
        protected virtual bool? Drive(int i)
        {
            if((ddr & (1 << i)) == 0)
            {
                return null;
            }
            if(overrideEnabled[i])
            {
                return overrideLevel[i];
            }
            return (port & (1 << i)) != 0;
        }

        protected virtual byte Levels()
        {
            var v = 0;
            for(var i = 0; i < width; i++)
            {
                var d = Drive(i);
                bool level;
                if(d.HasValue)
                {
                    level = d.Value;
                }
                else if(external[i].HasValue)
                {
                    level = external[i].Value;
                }
                else
                {
                    level = PullUp(i) || FloatingLevel;
                }
                if(level)
                {
                    v |= 1 << i;
                }
            }
            return (byte)v;
        }

        protected void Update(bool force = false)
        {
            byte driveHigh = 0, pullsLow = 0;
            for(var i = 0; i < width; i++)
            {
                var d = Drive(i);
                if(d == true)
                {
                    driveHigh |= (byte)(1 << i);
                }
                if(d == false)
                {
                    pullsLow |= (byte)(1 << i);
                }
            }
            for(var i = 0; i < width; i++)
            {
                var bit = 1 << i;
                if(force || ((driveHigh ^ lastDriveHigh) & bit) != 0)
                {
                    Connections[i].Set((driveHigh & bit) != 0);
                }
                if(force || ((pullsLow ^ lastPullsLow) & bit) != 0)
                {
                    Connections[8 + i].Set((pullsLow & bit) == 0);
                }
            }
            var driveChanged = driveHigh != lastDriveHigh || pullsLow != lastPullsLow;
            lastDriveHigh = driveHigh;
            lastPullsLow = pullsLow;
            if(driveChanged && !force)
            {
                DriveChanged?.Invoke();
            }
            var levels = Levels();
            var changed = (byte)(levels ^ lastLevels);
            lastLevels = levels;
            if(changed != 0 && !force)
            {
                for(var i = 0; i < width; i++)
                {
                    if((changed & (1 << i)) != 0)
                    {
                        PinChanged?.Invoke(i, (levels & (1 << i)) != 0);
                    }
                }
            }
        }

        protected readonly IMachine machine;
        protected readonly int width;
        private readonly bool?[] external = new bool?[8];
        protected readonly bool[] overrideEnabled = new bool[8];
        protected readonly bool[] overrideLevel = new bool[8];
        private readonly List<(object, bool)>[] overrideClaims = Enumerable.Range(0, 8).Select(_ => new List<(object, bool)>()).ToArray();
        private readonly bool pullUpRegister;
        protected byte ddr, port;
        private byte pue;
        private byte lastLevels, lastDriveHigh, lastPullsLow;
        private bool pullUpsDisabled;
    }
}
