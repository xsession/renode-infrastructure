//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// Classic megaAVR external interrupts INTn (EICRA/EICRB, EIMSK, EIFR) and pin-change interrupts
    /// PCINTn (PCICR, PCIFR, PCMSKn). All registers are reached through <see cref="AVR_RegisterAlias"/>
    /// (names "EICRA", "EICRB", "EIMSK", "EIFR", "PCICR", "PCIFR", "PCMSK0".."PCMSK3").
    /// <paramref name="intPins"/> lists the INTn pins ("portd.2 portd.3"); <paramref name="pcintPins"/> the
    /// PCINT groups separated by ';' with up to 8 pins each ("portb.0 ... portb.7; portc.0 ..."); "-" for an
    /// unused position. GPIO outputs 0-7 are INT0-INT7, 8-11 PCINT0-PCINT3 (connect them to the CPU
    /// vectors given by <paramref name="intVector"/> + n and <paramref name="pcintVector"/> + n).
    /// Parts whose INTn vectors are not consecutive (ATmega16: INT0 1, INT1 2, INT2 18) list them in
    /// <paramref name="intVectors"/> ("1 2 18"), and the same for PCINT groups in <paramref name="pcintVectors"/> (ATtiny2313A:
    /// "11 19 20"; groups with the same number share that vector); parts without pin-change interrupts set <paramref name="pcintVector"/> to -1.
    /// </summary>
    public class AVR_ExternalInterrupts : IAVRRegisterAliasOwner, INumberedGPIOOutput, IAVRInterruptAcknowledge
    {
        public AVR_ExternalInterrupts(IMachine machine, string intPins, string pcintPins, int intVector = 1, int pcintVector = 3, string intVectors = null,
                                      string pcintVectors = null)
        {
            this.intVectors = string.IsNullOrWhiteSpace(intVectors) ? null : Split(intVectors).Select(int.Parse).ToArray();
            this.pcintVectors = string.IsNullOrWhiteSpace(pcintVectors) ? null : Split(pcintVectors).Select(int.Parse).ToArray();
            this.machine = machine;
            this.intPinNames = Split(intPins);
            this.pcintPinNames = (pcintPins ?? "").Split(';').Select(Split).ToArray();
            this.intVector = intVector;
            this.pcintVector = pcintVector;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 12; i++)
            {
                c[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void Reset()
        {
            eicra = eicrb = eimsk = eifr = pcicr = pcifr = 0;
            Array.Clear(pcmsk, 0, pcmsk.Length);
            Update();
        }

        public byte ReadAlias(string register)
        {
            Resolve();
            switch(register)
            {
            case "EICRA": return eicra;
            case "EICRB": return eicrb;
            case "EIMSK": return eimsk;
            case "EIFR": return eifr;
            case "PCICR": return pcicr;
            case "PCIFR": return pcifr;
            default:
                if(register.StartsWith("PCMSK", StringComparison.Ordinal))
                {
                    return pcmsk[register[5] - '0'];
                }
                return 0;
            }
        }

        public void WriteAlias(string register, byte value)
        {
            Resolve();
            switch(register)
            {
            case "EICRA": eicra = (byte)(value & (1 << 2 * Math.Min(4, intPinNames.Length)) - 1); break;
            case "EICRB": eicrb = value; break;
            case "EIMSK": eimsk = (byte)(value & (1 << intPinNames.Length) - 1); break;
            case "EIFR": eifr &= (byte)~value; break;
            case "PCICR": pcicr = (byte)(value & (1 << pcintPinNames.Length) - 1); break;
            case "PCIFR": pcifr &= (byte)~value; break;
            default:
                if(register.StartsWith("PCMSK", StringComparison.Ordinal))
                {
                    var g = register[5] - '0';
                    pcmsk[g] = (byte)(value & (g < pcintPinNames.Length ? (1 << pcintPinNames[g].Length) - 1 : 0));
                }
                break;
            }
            Update();
        }

        public void InterruptAcknowledged(int vector)
        {
            var n = intVectors != null ? Array.IndexOf(intVectors, vector) : vector - intVector;
            if(n >= 0 && n < 8 && Sense(n) != 0)
            {
                eifr &= (byte)~(1 << n);
                Update();
            }
            if(pcintVectors != null)
            {
                for(var g = 0; g < pcintVectors.Length && g < 4; g++)
                {
                    if(pcintVectors[g] == vector)
                    {
                        pcifr &= (byte)~(1 << g);
                    }
                }
                Update();
                return;
            }
            n = vector - pcintVector;
            if(pcintVector >= 0 && n >= 0 && n < 4)
            {
                pcifr &= (byte)~(1 << n);
                Update();
            }
        }

        private static string[] Split(string s)
        {
            return (s ?? "").Split(new[] { ' ', ',' }, StringSplitOptions.RemoveEmptyEntries);
        }

        private int Sense(int n)
        {
            return n < 4 ? (eicra >> (2 * n)) & 3 : (eicrb >> (2 * (n - 4))) & 3;
        }

        private (AVR_Port, int) Lookup(string name)
        {
            if(name == "-")
            {
                return (null, 0);
            }
            var dot = name.LastIndexOf('.');
            var portName = name.Substring(0, dot);
            var pin = int.Parse(name.Substring(dot + 1));
            if(!machine.TryGetByName(portName.Contains(".") ? portName : "sysbus." + portName, out AVR_Port port))
            {
                this.Log(LogLevel.Error, "no AVR port named {0}", portName);
                return (null, 0);
            }
            return (port, pin);
        }

        // subscribe to the ports once the machine exists
        private void Resolve()
        {
            if(resolved)
            {
                return;
            }
            resolved = true;
            for(var n = 0; n < intPinNames.Length && n < 8; n++)
            {
                var (port, pin) = Lookup(intPinNames[n]);
                if(port == null)
                {
                    continue;
                }
                var index = n;
                intPorts[n] = (port, pin);
                port.PinChanged += (p, level) =>
                {
                    if(p == pin)
                    {
                        OnIntPin(index, level);
                    }
                };
            }
            for(var g = 0; g < pcintPinNames.Length && g < 4; g++)
            {
                for(var b = 0; b < pcintPinNames[g].Length && b < 8; b++)
                {
                    var (port, pin) = Lookup(pcintPinNames[g][b]);
                    if(port == null)
                    {
                        continue;
                    }
                    var group = g;
                    var bit = b;
                    port.PinChanged += (p, level) =>
                    {
                        if(p == pin && (pcmsk[group] & (1 << bit)) != 0)
                        {
                            pcifr |= (byte)(1 << group);
                            Update();
                        }
                    };
                }
            }
        }

        private void OnIntPin(int n, bool level)
        {
            switch(Sense(n))
            {
            case 1: eifr |= (byte)(1 << n); break;
            case 2: if(!level) { eifr |= (byte)(1 << n); } break;
            case 3: if(level) { eifr |= (byte)(1 << n); } break;
            default: break;     // low level: evaluated in Update
            }
            Update();
        }

        private void Update()
        {
            for(var n = 0; n < 8; n++)
            {
                bool active;
                if(Sense(n) == 0)
                {
                    var (port, pin) = intPorts[n];
                    active = port != null && !port.GetPinLevel(pin);
                }
                else
                {
                    active = (eifr & (1 << n)) != 0;
                }
                Connections[n].Set(active && (eimsk & (1 << n)) != 0);
            }
            if(pcintVectors != null)
            {
                // groups with the same vector (ATtiny861) drive the output of the first one
                for(var g = 0; g < pcintVectors.Length && g < 4; g++)
                {
                    if(Array.IndexOf(pcintVectors, pcintVectors[g]) != g)
                    {
                        continue;
                    }
                    var active = false;
                    for(var other = g; other < pcintVectors.Length && other < 4; other++)
                    {
                        active |= pcintVectors[other] == pcintVectors[g] && (pcifr & pcicr & (1 << other)) != 0;
                    }
                    Connections[8 + g].Set(active);
                }
                return;
            }
            for(var g = 0; g < 4; g++)
            {
                Connections[8 + g].Set((pcifr & pcicr & (1 << g)) != 0);
            }
        }

        private readonly IMachine machine;
        private readonly string[] intPinNames;
        private readonly string[][] pcintPinNames;
        private readonly int intVector, pcintVector;
        private readonly int[] intVectors;
        private readonly int[] pcintVectors;
        private readonly (AVR_Port, int)[] intPorts = new (AVR_Port, int)[8];
        private readonly byte[] pcmsk = new byte[4];
        private byte eicra, eicrb, eimsk, eifr, pcicr, pcifr;
        private bool resolved;
    }
}
