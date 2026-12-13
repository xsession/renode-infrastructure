//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.PIC
{
    /// <summary>One special function register.</summary>
    public class PICRegister
    {
        public string Name { get; internal set; }
        public uint Address { get; internal set; }
        public byte Value { get; set; }
        public byte PowerOn { get; internal set; }
        /// <summary>Implemented bits.</summary>
        public byte Implemented { get; internal set; }
        /// <summary>Bits the program cannot write, can only set, can only clear.</summary>
        public byte ReadOnly { get; internal set; }
        public byte SetOnly { get; internal set; }
        public byte ClearOnly { get; internal set; }

        /// <summary>Replaces the value when the program reads it.</summary>
        public Func<byte> Reading { get; set; }
        /// <summary>After a write: the old and the new value.</summary>
        public Action<byte, byte> Written { get; set; }

        internal byte Read()
        {
            return (byte)((Reading?.Invoke() ?? Value) & Implemented);
        }

        internal void Write(byte v)
        {
            var old = Value;
            var writable = Implemented & ~ReadOnly & ~SetOnly & ~ClearOnly;
            Value = (byte)((old & ~writable) | (v & writable));
            Value |= (byte)(v & SetOnly);
            Value &= (byte)(v | ~ClearOnly);
            Written?.Invoke(old, v);
        }
    }

    /// <summary>One bit field; a field the chip does not have reads 0 and ignores writes.</summary>
    public class PICField
    {
        internal PICField(PICRegister register, int shift, int width)
        {
            Register = register;
            this.shift = shift;
            mask = (1 << width) - 1;
        }

        public bool Exists => Register != null;
        public PICRegister Register { get; }
        public bool IsSet => Value != 0;

        public int Value
        {
            get => Register == null ? 0 : (Register.Value >> shift) & mask;
            set
            {
                if(Register != null)
                {
                    Register.Value = (byte)((Register.Value & ~(mask << shift)) | ((value & mask) << shift));
                }
            }
        }

        public int In(byte value) => Register == null ? 0 : (value >> shift) & mask;

        private readonly int shift;
        private readonly int mask;
    }

    /// <summary>
    /// The special function registers of an 8-bit PIC, the interrupt logic, clock selection, sleep and the watchdog. RAM is
    /// inside the core; this peripheral answers for it on the bus, so debuggers and the monitor see one data space.
    /// <paramref name="registers"/> has a line per register, made from Microchip's device files by tools/pic/gen_platforms.py:
    /// <c>name address power-on-value implemented read-only [set-only clear-only] field:bit[:width] ...</c> (hexadecimal).
    /// The models of the peripherals (PIC_Timer0, PIC_USART, ...) find their registers here by name. A register without a
    /// model keeps what is written to it.
    /// </summary>
    public partial class PIC_DataSpace : IBytePeripheral, IKnownSize
    {
        /// <param name="ram">Ranges of RAM: "20-7F A0-FF".</param>
        /// <param name="mirrors">Ranges that are the same as others: "F0-FF:70 101-101:1".</param>
        /// <param name="frequency">The crystal or external clock, in Hz.</param>
        /// <param name="oscillator">Clock selection: "fixed" (always <paramref name="frequency"/>) or a family with an internal
        /// oscillator: "12f675", "10f322", "12f1822", "18f4520".</param>
        /// <param name="config">Bus address of the first configuration word (byte for the PIC18).</param>
        /// <param name="flash">Program memory, to set it to its erased state.</param>
        /// <param name="calibration">The instruction the factory writes to its last word: RETLW or MOVLW with the oscillator calibration.</param>
        public PIC_DataSpace(IMachine machine, Interp8CPU cpu, string registers, string ram, string mirrors = "", double frequency = 4000000,
                             string oscillator = "fixed", ulong config = 0, string watchdog = "", Memory.MappedMemory flash = null, int calibration = 0)
        {
            this.machine = machine;
            this.oscillator = oscillator;
            this.config = config;
            this.watchdog = watchdog;
            CPU = cpu;
            is18 = cpu is PIC18;
            core = (cpu as PIC16)?.Core ?? "pic18";
            Size = is18 ? 0x1002 : 0x2000;
            CrystalFrequency = frequency;
            for(var a = 0L; flash != null && a < flash.Size; a += 2)
            {
                flash.WriteWord(a, (ushort)(calibration != 0 && a == flash.Size - 2 ? calibration : is18 ? 0xFFFF : core == "baseline" ? 0xFFF : 0x3FFF));
            }
            byAddress = new PICRegister[Size];
            var map = Enumerable.Repeat(0x4000u, 0x2000).ToArray();
            Ranges(ram, (a, _) => map[a] = a);
            ParseRegisters(registers);
            foreach(var r in byName.Values)
            {
                map[r.Address] = 0x8000 | r.Address;
            }
            if(!is18)
            {
                map[0x1F00] = 0x8000 | 0x1F00;
            }
            Ranges(mirrors, (a, to) => map[a] = map[to]);
            for(var a = 0u; a < (is18 ? 0x1000u : 0x2000u); a++)
            {
                cpu.SetOption(a, map[a]);
                if((map[a] & 0xC000) == 0x8000 && a < byAddress.Length)
                {
                    byAddress[a] = byAddress[map[a] & 0x3FFF];
                }
            }
            Clock = new CycleClock(machine, this, frequency, "oscillator");
            Clock.Changed += SetCoreSpeed;
            watchdogTimer = new LimitTimer(machine.ClockSource, 1000000, this, "watchdog", limit: 18000, enabled: false, eventEnabled: true);
            watchdogTimer.LimitReached += OnWatchdog;
            cpu.InterruptEntered += OnInterruptEntered;
            cpu.CoreEvent += OnCoreEvent;
            cpu.Starting += ReadConfiguration;
            cpu.WasReset += OnCoreReset;
            FindInterrupts();
            InitSystem();
            SetCoreSpeed();
            LoadPowerOnValues();
        }

        public long Size { get; }

        public Interp8CPU CPU { get; }

        /// <summary>The main oscillator (Fosc). An instruction takes four of its cycles.</summary>
        public CycleClock Clock { get; }

        public double CrystalFrequency { get; set; }

        /// <summary>All registers were set to their power-on values: models start anew.</summary>
        public event Action WasReset;

        public byte ReadByte(long offset)
        {
            var r = offset < byAddress.Length ? byAddress[offset] : null;
            if(r == null || CoreHas(offset))
            {
                return (byte)CPU.Peek((uint)offset);
            }
            return r.Read();
        }

        public void WriteByte(long offset, byte value)
        {
            if(!is18 && offset >= 0x1F00)
            {
                WritePseudo((uint)offset, value);
                return;
            }
            if(offset == 0x1000)
            {
                TableWrite?.Invoke(CPU.Peek(0x10001), value);
                return;
            }
            var r = offset < byAddress.Length ? byAddress[offset] : null;
            if(r == null || CoreHas(offset))
            {
                CPU.Poke((uint)offset, value);
                return;
            }
            r.Write(value);
        }

        /// <summary>PIC18 TBLWT: the table pointer and TABLAT.</summary>
        public event Action<uint, byte> TableWrite;

        /// <summary>The first of these registers the chip has, or null.</summary>
        public PICRegister Register(params string[] names)
        {
            return names.Select(n => byName.TryGetValue(n, out var r) ? r : null).FirstOrDefault(r => r != null);
        }

        /// <summary>The first of these fields the chip has; "REGISTER.FIELD" looks in one register.</summary>
        public PICField Field(params string[] names)
        {
            return names.Select(n => fields.TryGetValue(n, out var f) ? f : null).FirstOrDefault(f => f != null) ?? NoField;
        }

        /// <summary>Calls <paramref name="use"/> with the port and bit of a pin such as "C2", now or when the port is created.</summary>
        public void WithPin(string pin, Action<PIC_Port, int> use)
        {
            if(string.IsNullOrEmpty(pin))
            {
                return;
            }
            var bit = pin[pin.Length - 1] - '0';
            var name = pin.Substring(0, pin.Length - 1);
            if(ports.TryGetValue(name, out var port))
            {
                use(port, bit);
            }
            else
            {
                PortAdded += (n, p) =>
                {
                    if(n == name)
                    {
                        use(p, bit);
                    }
                };
            }
        }

        internal void AddPort(string name, PIC_Port port)
        {
            ports[name] = port;
            PortAdded?.Invoke(name, port);
        }

        private event Action<string, PIC_Port> PortAdded;

        private readonly Dictionary<string, PIC_Port> ports = new Dictionary<string, PIC_Port>();

        public void Reset()
        {
            // the core's own reset calls OnCoreReset
        }

        internal IMachine Machine => machine;

        private static void Ranges(string text, Action<uint, uint> each)
        {
            foreach(var item in (text ?? "").Split(new[] { ' ', ',', '\n', '\r' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var parts = item.Split(':');
                var ends = parts[0].Split('-').Select(x => Convert.ToUInt32(x, 16)).ToArray();
                var to = parts.Length > 1 ? Convert.ToUInt32(parts[1], 16) : 0;
                for(var a = ends[0]; a <= ends[ends.Length - 1]; a++)
                {
                    each(a, to + (a - ends[0]));
                }
            }
        }

        private void ParseRegisters(string text)
        {
            foreach(var line in text.Split(new[] { '\n' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var words = line.Split(new[] { ' ', '\t', '\r' }, StringSplitOptions.RemoveEmptyEntries);
                if(words.Length == 0)
                {
                    continue;
                }
                var numbers = words.Skip(1).TakeWhile(w => !w.Contains(":")).ToArray();
                if(numbers.Length < 4)
                {
                    throw new ConstructionException($"Register line '{line}': name address power-on implemented read-only, then fields");
                }
                byte Number(int i) => i < numbers.Length ? Convert.ToByte(numbers[i], 16) : (byte)0;
                var r = new PICRegister
                {
                    Name = words[0], Address = Convert.ToUInt32(numbers[0], 16), PowerOn = Number(1), Implemented = Number(2), ReadOnly = Number(3),
                    SetOnly = Number(4), ClearOnly = Number(5),
                };
                if(r.Address >= byAddress.Length)
                {
                    throw new ConstructionException($"Register {r.Name}: address 0x{r.Address:X} is outside the data space");
                }
                byAddress[r.Address] = r;
                byName[r.Name] = r;
                foreach(var f in words.Skip(1 + numbers.Length))
                {
                    var p = f.Split(':');
                    var field = new PICField(r, int.Parse(p[1], CultureInfo.InvariantCulture), p.Length > 2 ? int.Parse(p[2], CultureInfo.InvariantCulture) : 1);
                    fields[r.Name + "." + p[0]] = field;
                    if(!fields.ContainsKey(p[0]))
                    {
                        fields[p[0]] = field;
                    }
                }
            }
        }

        // registers that live inside the core
        private bool CoreHas(long a)
        {
            if(is18)
            {
                return (a >= 0xFD8 && a <= 0xFEF) || a >= 0xFF3;
            }
            switch(core)
            {
            case "baseline": return (a & 0x1F) == 0 || ((a & 0x1F) >= 2 && (a & 0x1F) <= 4);
            case "midrange": return (a & 0x7F) == 0 || ((a & 0x7F) >= 2 && (a & 0x7F) <= 4) || (a & 0x7F) == 10;
            default: return (a & 0x7F) <= 10 || (a >= 0xFE4 && a <= 0xFEF);
            }
        }

        private void LoadPowerOnValues()
        {
            foreach(var r in byName.Values)
            {
                r.Value = r.PowerOn;
            }
        }

        private void SetCoreSpeed()
        {
            CPU.CyclesPerSecond = Clock.Frequency / 4;
        }

        private static readonly PICField NoField = new PICField(null, 0, 1);

        private readonly IMachine machine;
        private readonly bool is18;
        private readonly string core;
        private readonly string oscillator;
        private readonly string watchdog;
        private readonly ulong config;
        private readonly PICRegister[] byAddress;
        private readonly Dictionary<string, PICRegister> byName = new Dictionary<string, PICRegister>();
        private readonly Dictionary<string, PICField> fields = new Dictionary<string, PICField>();
    }
}
