//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.AVR;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.ColdFire
{
    /// <summary>
    /// The register block of an MCF5206e at MBAR: system integration module (interrupt controller, software watchdog, reset status),
    /// and the way to the modules, which are peripherals of their own. Chip select, DRAM controller and bus registers keep what is
    /// written to them; what memory is where on a board is said by its platform. GPIO inputs 1 to 7 request external interrupts of
    /// that level. The block stays where the platform has it: a program that writes another address to MBAR, or to RAMBAR for the
    /// internal RAM (constructor parameter sram), gets a warning.
    /// </summary>
    public class MCF5206E_SIM : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        /// <param name="frequency">The processor clock.</param>
        public MCF5206E_SIM(IMachine machine, CPU32 cpu, double frequency = 54000000, IBusPeripheral sram = null)
        {
            this.machine = machine;
            this.cpu = cpu;
            this.sram = sram;
            Clock = new CycleClock(machine, this, frequency, "clock");
            watchdog = Clock.NewAlarm("watchdog", OnWatchdog);
            cpu.InterruptAcknowledge = Acknowledge;
            cpu.ControlRegisterWritten += OnControlRegister;
            cpu.ResetInstruction += () => ResetModules();
            Reset();
        }

        public long Size => 0x400;

        public CycleClock Clock { get; }

        public double Frequency
        {
            get => Clock.Frequency;
            set => Clock.Frequency = value;
        }

        public byte ReadByte(long offset) => (byte)Read((int)offset, 1);

        public ushort ReadWord(long offset) => (ushort)Read((int)offset, 2);

        public uint ReadDoubleWord(long offset) => Read((int)offset, 4);

        public void WriteByte(long offset, byte value) => Write((int)offset, 1, value);

        public void WriteWord(long offset, ushort value) => Write((int)offset, 2, value);

        public void WriteDoubleWord(long offset, uint value) => Write((int)offset, 4, value);

        public void OnGPIO(int number, bool value)
        {
            if(number >= 1 && number <= 7)
            {
                SetRequest(number, value);
            }
        }

        public void Reset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[0x03] = 0xC0;
            for(var i = 1; i <= 7; i++)
            {
                registers[0x13 + i] = (byte)(i << 2);
            }
            registers[0x1B] = 0x1C;
            registers[0x1C] = registers[0x1D] = registers[0x1E] = 0x80;
            registers[IMR] = 0x3F;
            registers[IMR + 1] = 0xFE;
            registers[RSR] = (byte)(resetByWatchdog ? 0x20 : 0x80);
            registers[SWIVR] = 0x0F;
            resetByWatchdog = false;
            protectionWritten = false;
            half = false;
            requests = 0;
            watchdog.Cancel();
            UpdateInterrupts();
        }

        /// <summary>A module at MBAR + <paramref name="start"/>, with the interrupt source number of IMR and IPR.</summary>
        internal void AddModule(IMCFModule module, int start, int size)
        {
            modules.Add((start, start + size, module));
        }

        /// <summary>An interrupt request: 1 to 7 external, 8 watchdog, 9 and 10 timers, 11 M-Bus, 12 and 13 UARTs, 14 and 15 DMA.</summary>
        internal void SetRequest(int source, bool active)
        {
            var old = requests;
            requests = active ? requests | 1 << source : requests & ~(1 << source);
            if(old != requests)
            {
                UpdateInterrupts();
            }
        }

        /// <summary>The vector a source gives when its ICR says no autovector.</summary>
        internal void SetVectorSource(int source, Func<int> vector) => vectors[source] = vector;

        private uint Read(int offset, int size)
        {
            foreach(var (start, end, module) in modules)
            {
                if(offset >= start && offset < end)
                {
                    return module.Read(offset - start, size);
                }
            }
            uint v = 0;
            for(var i = 0; i < size; i++)
            {
                v = v << 8 | ReadRegister(offset + i);
            }
            return v;
        }

        private void Write(int offset, int size, uint value)
        {
            foreach(var (start, end, module) in modules)
            {
                if(offset >= start && offset < end)
                {
                    module.Write(offset - start, size, value);
                    return;
                }
            }
            for(var i = 0; i < size; i++)
            {
                WriteRegister(offset + i, (byte)(value >> (8 * (size - 1 - i))));
            }
        }

        private byte ReadRegister(int offset)
        {
            switch(offset)
            {
            case IPR: return (byte)(requests >> 8);
            case IPR + 1: return (byte)requests;
            default: return offset < registers.Length ? registers[offset] : (byte)0;
            }
        }

        private void WriteRegister(int offset, byte value)
        {
            if(offset >= registers.Length)
            {
                return;
            }
            switch(offset)
            {
            case IPR: case IPR + 1: return;
            case RSR: registers[RSR] &= (byte)~value; return;
            case SYPCR:
                if(protectionWritten)
                {
                    return;
                }
                protectionWritten = true;
                registers[SYPCR] = value;
                Service();
                return;
            case SWSR:
                if(half && value == 0xAA)
                {
                    SetRequest(8, false);
                    Service();
                }
                half = value == 0x55;
                return;
            }
            if(offset >= 0x14 && offset <= 0x1A)
            {
                value = (byte)((value & 0x83) | (offset - 0x13) << 2);      // the level of an external interrupt is fixed
            }
            else if(offset == 0x1B)
            {
                value = (byte)((value & 3) | 0x1C);
            }
            else if(offset >= 0x1C && offset <= 0x1E)
            {
                value |= 0x80;
            }
            registers[offset] = value;
            if(offset >= 0x14 && offset <= IMR + 1)
            {
                UpdateInterrupts();
            }
        }

        private int Pending => requests & ~(registers[IMR] << 8 | registers[IMR + 1]);

        private void UpdateInterrupts()
        {
            var level = 0;
            var p = Pending;
            for(var n = 1; n < 16; n++)
            {
                if((p & 1 << n) != 0)
                {
                    level = Math.Max(level, registers[0x13 + n] >> 2 & 7);
                }
            }
            if(level != cpu.InterruptLevel)
            {
                cpu.SetInterruptLevel(level);
            }
        }

        private int Acknowledge(int level)
        {
            var best = -1;
            var p = Pending;
            for(var n = 1; n < 16; n++)
            {
                var icr = registers[0x13 + n];
                if((p & 1 << n) != 0 && (icr >> 2 & 7) == level && (best < 0 || (icr & 3) > (registers[0x13 + best] & 3)))
                {
                    best = n;
                }
            }
            if(best < 0)
            {
                return 24;                      // spurious
            }
            if((registers[0x13 + best] & 0x80) != 0)
            {
                return -1;
            }
            if(best == 8)
            {
                SetRequest(8, false);
                return registers[SWIVR];
            }
            if(vectors[best] == null)
            {
                this.Log(LogLevel.Warning, "External interrupt {0} has no autovector (ICR) and nothing gives a vector: taken as autovector", best);
                return -1;
            }
            return vectors[best]();
        }

        private void Service()
        {
            var v = registers[SYPCR];
            if((v & 0x80) == 0)
            {
                watchdog.Cancel();
                return;
            }
            watchdog.In(1UL << (((v & 0x20) != 0 ? 18 : 9) + 2 * (v >> 3 & 3)));
        }

        private void OnWatchdog()
        {
            if((registers[SYPCR] & 0x40) != 0)
            {
                this.Log(LogLevel.Info, "Software watchdog: reset");
                resetByWatchdog = true;
                machine.RequestReset();
                return;
            }
            SetRequest(8, true);
            Service();
        }

        private void ResetModules()
        {
            foreach(var m in modules)
            {
                m.Module.Reset();
            }
        }

        private void OnControlRegister(uint register, uint value)
        {
            if(register == 0xC0F && (value & 1) != 0)
            {
                CheckPlace(this, value & 0xFFFFFC00);
            }
            else if(register == 0xC04 && (value & 1) != 0 && sram != null)
            {
                CheckPlace(sram, value & 0xFFFFE000);
            }
        }

        private void CheckPlace(IBusPeripheral peripheral, ulong address)
        {
            var bus = machine.SystemBus;
            var at = bus.GetRegistrationPoints(peripheral).OfType<BusRangeRegistration>().FirstOrDefault();
            if(at != null && at.Range.StartAddress == address)
            {
                return;
            }
            this.Log(LogLevel.Warning, "The program puts {0} at 0x{1:X}, this platform has it at 0x{2:X}: give it that address in the .repl file",
                     peripheral == this ? "the registers (MBAR)" : "the internal RAM (RAMBAR)", address, at?.Range.StartAddress ?? 0);
        }

        private const int IMR = 0x36, IPR = 0x3A, RSR = 0x40, SYPCR = 0x41, SWIVR = 0x42, SWSR = 0x43;

        private readonly IMachine machine;
        private readonly CPU32 cpu;
        private readonly IBusPeripheral sram;
        private readonly CycleClock.Alarm watchdog;
        private readonly byte[] registers = new byte[0x100];
        private readonly Func<int>[] vectors = new Func<int>[16];
        private readonly List<(int Start, int End, IMCFModule Module)> modules = new List<(int, int, IMCFModule)>();
        private int requests;
        private bool protectionWritten, half, resetByWatchdog;
    }

    /// <summary>A module in the register block.</summary>
    internal interface IMCFModule
    {
        uint Read(int offset, int size);

        void Write(int offset, int size, uint value);

        void Reset();
    }

    /// <summary>The parallel port PP0 to PP7. GPIO outputs and inputs as on <see cref="AVR_Port"/>.</summary>
    public class MCF5206E_Port : AVR_Port, IMCFModule
    {
        public MCF5206E_Port(IMachine machine, MCF5206E_SIM sim) : base(machine)
        {
            sim.AddModule(this, 0x1C5, 8);
        }

        uint IMCFModule.Read(int offset, int size) => offset == 0 ? Ddr : offset == 4 ? (uint)((port & ddr) | (Levels() & ~ddr)) & 0xFF : 0;

        void IMCFModule.Write(int offset, int size, uint value)
        {
            if(offset == 0)
            {
                ddr = (byte)value;
            }
            else if(offset == 4)
            {
                port = (byte)value;
            }
            Update();
        }

        protected override bool PullUp(int i) => false;
    }
}
