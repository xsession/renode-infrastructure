//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Parts;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>A part number the model answers for, its usual I2C address (0: SPI only) and the model's argument that selects it.</summary>
    [AttributeUsage(AttributeTargets.Class, AllowMultiple = true, Inherited = false)]
    public class ChipAttribute : Attribute
    {
        public ChipAttribute(string name, int address, string variant = null)
        {
            Name = name;
            Address = address;
            Variant = variant;
        }

        public string Name { get; }
        public int Address { get; }
        public string Variant { get; }
    }

    /// <summary>What a property of a sensor model measures: its unit and the range the part is made for.</summary>
    [AttributeUsage(AttributeTargets.Property)]
    public class MeasuresAttribute : Attribute
    {
        public MeasuresAttribute(string unit, double low, double high)
        {
            Unit = unit;
            Low = low;
            High = high;
        }

        public string Unit { get; }
        public double Low { get; }
        public double High { get; }
    }

    /// <summary>
    /// What every sensor model here shares: samples at their time in virtual time, and the interrupt pin.
    /// <para>A sample is due after <see cref="Single"/>, or every period after <see cref="Continuous"/>. It is taken when
    /// the bus next touches the chip at or after that time; with <see cref="InterruptUsed"/> it is also taken on time when
    /// nothing touches the chip, so that the pin can wake the firmware. <see cref="Sample"/> latches the values.</para>
    /// <para>A real chip that does not acknowledge is modelled as reads of 0xFF: Renode's I2C devices cannot refuse a byte.</para>
    /// </summary>
    public abstract class SensorChip : II2CPeripheral, ISPIPeripheral, IGPIOReceiver
    {
        protected SensorChip(IMachine machine)
        {
            this.machine = machine;
            Interrupt = new GPIO();
        }

        public GPIO Interrupt { get; }

        public virtual void Reset()
        {
            StopSampling();
            PowerOn();
        }

        /// <summary>I2C: the bytes of one write, or the part of it one call of the controller carries.</summary>
        public abstract void Write(byte[] data);
        public abstract byte[] Read(int count = 1);

        public virtual void FinishTransmission()
        {
        }

        public virtual byte Transmit(byte data)
        {
            this.Log(LogLevel.Warning, "This chip has no SPI port");
            return 0xFF;
        }

        public virtual void OnGPIO(int number, bool value)
        {
        }

        /// <summary>The registers and state after the supply comes up.</summary>
        protected abstract void PowerOn();

        /// <summary>A conversion is done: latch the measured values.</summary>
        protected abstract void Sample();

        /// <summary>The pin follows the samples, so they have to be taken on time.</summary>
        protected virtual bool InterruptUsed => false;

        protected void Continuous(double period)
        {
            this.period = period;
            due = Now + period;
            Schedule();
        }

        /// <summary>One sample <paramref name="delay"/> seconds from now; a continuous series ends.</summary>
        protected void Single(double delay)
        {
            period = 0;
            due = Now + delay;
            Schedule();
        }

        protected void StopSampling()
        {
            period = 0;
            due = double.MaxValue;
            generation++;
        }

        protected bool Converting => due != double.MaxValue;

        protected double Period => period;

        protected double Now => PartTime.Now(machine);

        /// <summary>Take the samples that are due. After a long silence only the last ones are taken.</summary>
        protected void Update()
        {
            var now = Now;
            if(now < due)
            {
                return;
            }
            if(period <= 0)
            {
                due = double.MaxValue;
                Sample();
                return;
            }
            var missed = Math.Floor((now - due) / period);
            if(missed > MostSamplesAtOnce)
            {
                due += (missed - MostSamplesAtOnce) * period;
            }
            while(now >= due)
            {
                due += period;
                Sample();
                if(period <= 0)
                {
                    return;                                             // the sample ended the series
                }
            }
        }

        private void Schedule()
        {
            var mine = ++generation;
            if(due == double.MaxValue || !InterruptUsed)
            {
                return;
            }
            PartTime.After(machine, Math.Max(1e-6, due - machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds + 1e-6), () =>
            {
                if(mine == generation)
                {
                    Update();
                    Schedule();
                }
            });
        }

        protected static int Clamp(double value, int low, int high)
        {
            return (int)Math.Max(low, Math.Min(high, Math.Round(value)));
        }

        /// <summary>Two's complement of <paramref name="bits"/> bits, limited to what they can hold.</summary>
        protected static int Signed(double value, int bits)
        {
            return Clamp(value, -(1 << bits - 1), (1 << bits - 1) - 1) & (int)((1L << bits) - 1);
        }

        protected static int Unsigned(double value, int bits)
        {
            return Clamp(value, 0, (int)((1L << bits) - 1));
        }

        protected static byte Crc8(IEnumerable<byte> data, int polynomial, int start)
        {
            var crc = start;
            foreach(var value in data)
            {
                crc ^= value;
                for(var bit = 0; bit < 8; bit++)
                {
                    crc = (crc & 0x80) != 0 ? crc << 1 ^ polynomial : crc << 1;
                }
                crc &= 0xFF;
            }
            return (byte)crc;
        }

        protected readonly IMachine machine;
        private double due = double.MaxValue;
        private double period;
        private int generation;

        protected const int MostSamplesAtOnce = 64;
    }

    /// <summary>
    /// A chip with 8-bit registers: the first byte written is the register's address, the next ones go to it and, with
    /// <see cref="Next"/>, to those after it; a read goes on from there. Over SPI the first byte is the address too, with
    /// <see cref="SpiRead"/> telling a read.
    /// </summary>
    public abstract class RegisterChip : SensorChip
    {
        protected RegisterChip(IMachine machine) : base(machine)
        {
        }

        public override void Reset()
        {
            Array.Clear(Registers, 0, Registers.Length);
            pointer = 0;
            addressed = false;
            base.Reset();
        }

        public override void Write(byte[] data)
        {
            Update();
            foreach(var value in data)
            {
                if(!addressed)
                {
                    addressed = true;
                    pointer = Address(value);
                    continue;
                }
                var at = pointer;
                pointer = Next(at);
                WriteRegister(at, value);
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            addressed = false;
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                var at = pointer;
                pointer = Next(at);
                answer[i] = ReadRegister(at);
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            addressed = false;
            spiBytes = 0;
        }

        public override byte Transmit(byte data)
        {
            if(spiBytes++ == 0)
            {
                Update();
                spiReads = SpiRead(data);
                pointer = SpiAddress(data);
                return 0xFF;
            }
            if(spiReads && spiBytes - 2 < SpiDummyBytes)
            {
                return 0xFF;
            }
            var at = pointer;
            pointer = SpiNext(at);
            if(spiReads)
            {
                return ReadRegister(at);
            }
            WriteRegister(at, data);
            return 0xFF;
        }

        /// <summary>The register a first byte means, for chips that keep flags in it.</summary>
        protected virtual int Address(byte first) => first;
        protected virtual int Next(int register) => register + 1 & 0xFF;
        protected virtual bool SpiRead(byte first) => (first & 0x80) != 0;
        protected virtual int SpiAddress(byte first) => first & 0x7F;
        protected virtual int SpiNext(int register) => Next(register);
        protected virtual int SpiDummyBytes => 0;

        protected virtual byte ReadRegister(int register) => Registers[register];

        protected virtual void WriteRegister(int register, byte value)
        {
            Registers[register] = value;
        }

        /// <summary>Put <paramref name="value"/> into the registers from <paramref name="register"/> on, low byte first.</summary>
        protected void Little(int register, int value, int bytes = 2)
        {
            for(var i = 0; i < bytes; i++)
            {
                Registers[register + i] = (byte)(value >> 8 * i);
            }
        }

        protected void Big(int register, int value, int bytes = 2)
        {
            for(var i = 0; i < bytes; i++)
            {
                Registers[register + i] = (byte)(value >> 8 * (bytes - 1 - i));
            }
        }

        protected int Bits(int register, int lowest, int count) => Registers[register] >> lowest & (1 << count) - 1;

        protected bool Bit(int register, int bit) => (Registers[register] >> bit & 1) != 0;

        protected void Put(int register, int bit, bool value)
        {
            Registers[register] = (byte)(value ? Registers[register] | 1 << bit : Registers[register] & ~(1 << bit));
        }

        protected readonly byte[] Registers = new byte[256];
        private int pointer, spiBytes;
        private bool addressed, spiReads;
    }

    /// <summary>
    /// A chip with 16-bit registers behind a pointer that stays where it is, as TI's and its relatives': a write carries
    /// the register's number and two bytes, a read gives the register again and again (or the next ones, with
    /// <see cref="Next"/>). The high byte comes first unless the chip says otherwise.
    /// </summary>
    public abstract class WordChip : SensorChip
    {
        protected WordChip(IMachine machine, bool lowByteFirst = false) : base(machine)
        {
            this.lowByteFirst = lowByteFirst;
        }

        public override void Reset()
        {
            Array.Clear(Registers, 0, Registers.Length);
            pointer = 0;
            FinishTransmission();
            base.Reset();
        }

        public override void Write(byte[] data)
        {
            Update();
            foreach(var value in data)
            {
                if(!addressed)
                {
                    addressed = true;
                    second = false;
                    pointer = Address(value);
                    continue;
                }
                if(!second)
                {
                    first = value;
                    second = true;
                    continue;
                }
                second = false;
                var at = pointer;
                pointer = Next(at);
                WriteRegister(at, lowByteFirst ? value << 8 | first : first << 8 | value);
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            if(addressed)
            {
                addressed = second = false;
            }
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                if(!second)
                {
                    word = ReadRegister(pointer);
                }
                answer[i] = (byte)(second == lowByteFirst ? word >> 8 : word);
                if(second)
                {
                    pointer = Next(pointer);
                }
                second = !second;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            addressed = second = false;
        }

        protected virtual int Address(byte first) => first;
        protected virtual int Next(int register) => register;

        protected virtual int ReadRegister(int register) => Registers[register];

        protected virtual void WriteRegister(int register, int value)
        {
            Registers[register] = value;
        }

        protected readonly int[] Registers = new int[256];
        private readonly bool lowByteFirst;
        private int pointer, word;
        private byte first;
        private bool addressed, second;
    }

    /// <summary>
    /// A chip that takes commands instead of registers (Sensirion and others): a command of one or two bytes, perhaps with
    /// arguments, and after its time an answer to read. Words on the bus are followed by a CRC-8. A read before the answer
    /// is ready is not acknowledged by the real chip.
    /// </summary>
    public abstract class CommandChip : SensorChip
    {
        protected CommandChip(IMachine machine, int commandBytes = 2, int polynomial = 0x31, int start = 0xFF) : base(machine)
        {
            this.commandBytes = commandBytes;
            this.polynomial = polynomial;
            this.start = start;
        }

        public override void Reset()
        {
            written.Clear();
            Silence();
            base.Reset();
        }

        public override void Write(byte[] data)
        {
            written.AddRange(data);
        }

        public override byte[] Read(int count = 1)
        {
            Execute();
            Update();
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = reply != null && Now >= readyAt && position < reply.Length ? reply[position++] : (byte)0xFF;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            Execute();
        }

        /// <summary>Do a command. <paramref name="arguments"/> are the bytes after it, checksums included.</summary>
        protected abstract void Command(int command, byte[] arguments);

        /// <summary>The answer to read, ready after <paramref name="delay"/> seconds.</summary>
        protected void Answer(double delay, params byte[] bytes)
        {
            reply = bytes;
            position = 0;
            readyAt = Now + delay;
        }

        /// <summary>Words to read, each with its CRC.</summary>
        protected void AnswerWords(double delay, params int[] words)
        {
            Answer(delay, WithCrc(words));
        }

        protected void Silence()
        {
            reply = null;
            position = 0;
        }

        protected byte[] WithCrc(params int[] words)
        {
            var bytes = new List<byte>();
            foreach(var word in words)
            {
                var pair = new[] { (byte)(word >> 8), (byte)word };
                bytes.AddRange(pair);
                bytes.Add(Crc8(pair, polynomial, start));
            }
            return bytes.ToArray();
        }

        /// <summary>The words among a command's arguments; one with a wrong CRC makes the whole command void (null).</summary>
        protected int[] Words(byte[] arguments)
        {
            var words = new int[arguments.Length / 3];
            for(var i = 0; i < words.Length; i++)
            {
                if(Crc8(new[] { arguments[3 * i], arguments[3 * i + 1] }, polynomial, start) != arguments[3 * i + 2])
                {
                    this.Log(LogLevel.Warning, "Wrong CRC in the arguments of a command");
                    return null;
                }
                words[i] = arguments[3 * i] << 8 | arguments[3 * i + 1];
            }
            return words;
        }

        protected override void Sample()
        {
        }

        private void Execute()
        {
            if(written.Count < commandBytes)
            {
                written.Clear();
                return;
            }
            var command = commandBytes == 1 ? written[0] : written[0] << 8 | written[1];
            var arguments = written.GetRange(commandBytes, written.Count - commandBytes).ToArray();
            written.Clear();
            Update();
            Command(command, arguments);
        }

        private readonly int commandBytes, polynomial, start;
        private readonly List<byte> written = new List<byte>();
        private byte[] reply;
        private int position;
        private double readyAt;
    }
}
