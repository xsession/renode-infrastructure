using System;
//
// Copyright (c) 2010-2024 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Extensions;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    public class SAMD21_GPIO : BaseGPIOPort, IBytePeripheral, IDoubleWordPeripheral, IProvidesRegisterCollection<ByteRegisterCollection>, IKnownSize
    {
        public SAMD21_GPIO(IMachine machine) : base(machine, NumberOfPins)
        {
            RegistersCollection = new ByteRegisterCollection(this);
            configurationRegister = new DoubleWordRegister(this);

            pinIsOutput = new bool[NumberOfPins];
            pinInputEnabled = new bool[NumberOfPins];
            pullEnabled = new bool[NumberOfPins];
            externallyDriven = new bool[NumberOfPins];

            DefineRegisters();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset != (long)Registers.WriteConfiguration)
            {
                return this.ReadDoubleWordUsingByte(offset);
            }
            // NOTE: We are using additional DoubleWordRegister for WriteConfiguration (0x28)
            //       to simplify implementation of transactions
            return configurationRegister.Read();
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset != (long)Registers.WriteConfiguration)
            {
                this.WriteDoubleWordUsingByte(offset, value);
                return;
            }
            // NOTE: We are using additional DoubleWordRegister for WriteConfiguration (0x28)
            //       to simplify implementation of transactions
            configurationRegister.Write(0, value);
        }

        public byte ReadByte(long offset)
        {
            return RegistersCollection.Read(offset);
        }

        public void WriteByte(long offset, byte value)
        {
            RegistersCollection.Write(offset, value);
        }

        public ByteRegisterCollection RegistersCollection { get; }

        /// <summary>(pin, level): the level of an input pin changed (for the EIC).</summary>
        public event Action<int, bool> InputChanged;

        public bool PinLevel(int number) => number >= 0 && number < NumberOfPins && InputLevel(number);

        public override void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= NumberOfPins)
            {
                return;
            }
            var before = InputLevelRaw(number);
            externallyDriven[number] = true;
            base.OnGPIO(number, value);
            Notify(number, before);
        }

        private bool InputLevelRaw(int index)
        {
            if(pinIsOutput[index])
            {
                return Connections[index].IsSet;
            }
            return !externallyDriven[index] && pullEnabled[index] ? Connections[index].IsSet : State[index];
        }

        private void Notify(int index, bool before)
        {
            var now = InputLevelRaw(index);
            if(now != before)
            {
                InputChanged?.Invoke(index, now);
            }
        }

        /// <summary>Stop driving pin <paramref name="number"/> from outside: an input then reads its pull resistor.</summary>
        public void Release(int number)
        {
            if(number >= 0 && number < NumberOfPins)
            {
                var before = InputLevelRaw(number);
                externallyDriven[number] = false;
                Notify(number, before);
            }
        }

        // IN: the external level, or the pull resistor (PULLEN, its direction from OUT) when nothing drives the pin
        private bool InputLevel(int index)
        {
            if(!pinInputEnabled[index])
            {
                return false;
            }
            if(pinIsOutput[index])
            {
                return Connections[index].IsSet;
            }
            if(!externallyDriven[index] && pullEnabled[index])
            {
                return Connections[index].IsSet;
            }
            return State[index];
        }

        public long Size => 0x80;

        public const int NumberOfPins = 32;

        private void DefineRegisters()
        {
            Registers.Direction.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"DIR[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => pinIsOutput[index * 8 + j],
                    writeCallback: (j, _, value) => pinIsOutput[index * 8 + j] = value);
            });

            Registers.DirectionClear.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"DIRCLR[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => pinIsOutput[index * 8 + j],
                    writeCallback: (j, _, value) => { if(value) pinIsOutput[index * 8 + j] = false; });
            });

            Registers.DirectionSet.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"DIRSET[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => pinIsOutput[index * 8 + j],
                    writeCallback: (j, _, value) => { if(value) pinIsOutput[index * 8 + j] = true; });
            });

            Registers.DirectionToggle.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"DIRTGL[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => pinIsOutput[index * 8 + j],
                    writeCallback: (j, _, value) => { if(value) pinIsOutput[index * 8 + j] ^= true; });
            });

            Registers.Output.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"OUT[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => Connections[index * 8 + j].IsSet,
                    writeCallback: (j, _, value) => Connections[index * 8 + j].Set(value));
            });

            Registers.OutputClear.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"OUTCLR[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => Connections[index * 8 + j].IsSet,
                    writeCallback: (j, _, value) => { if(value) Connections[index * 8 + j].Unset(); });
            });

            Registers.OutputSet.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"OUTSET[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => Connections[index * 8 + j].IsSet,
                    writeCallback: (j, _, value) => { if(value) Connections[index * 8 + j].Set(); });
            });

            Registers.OutputToggle.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"OUTTGL[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => Connections[index * 8 + j].IsSet,
                    writeCallback: (j, _, value) => { if(value) Connections[index * 8 + j].Toggle(); });
            });

            Registers.Input.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, FieldMode.Read, name: $"IN[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => InputLevel(index * 8 + j));
            });

            configurationRegister
                .WithValueField(0, 16, out var pinMask, name: "PINMASK")
                .WithTaggedFlag("PMUXEN", 16)
                .WithFlag(17, out var pinInputBuffer, name: "INEN")
                .WithFlag(18, out var pinPull, name: "PULLEN")
                .WithReservedBits(19, 3)
                .WithTaggedFlag("DRVSTR", 22)
                .WithReservedBits(23, 1)
                .WithTag("PMUX", 24, 4)
                .WithTaggedFlag("WRPMUX", 28)
                .WithReservedBits(29, 1)
                .WithFlag(30, out var writePinConfig, name: "WRPINCFG")
                .WithFlag(31, out var halfWordSelect, name: "HWSEL")
                .WithWriteCallback((_, __) =>
                {
                    if(!writePinConfig.Value)
                    {
                        return;
                    }

                    var mask = pinMask.Value << (halfWordSelect.Value ? 16 : 0);
                    BitHelper.ForeachActiveBit(mask, index =>
                    {
                        pinInputEnabled[index] = pinInputBuffer.Value;
                        pullEnabled[index] = pinPull.Value;
                    });
                });

            Registers.PinConfiguration.DefineMany(this, NumberOfPins, (register, index) =>
            {
                register
                    .WithTaggedFlag("PMUXEN", 0)
                    .WithFlag(1, name: "INEN",
                        valueProviderCallback: _ => pinInputEnabled[index],
                        writeCallback: (_, value) => pinInputEnabled[index] = value)
                    .WithFlag(2, name: "PULLEN",
                        valueProviderCallback: _ => pullEnabled[index],
                        writeCallback: (_, value) => pullEnabled[index] = value)
                    .WithReservedBits(3, 3)
                    .WithTaggedFlag("DRVSTR", 6)
                    .WithReservedBits(7, 1)
                ;
            });
        }

        private readonly bool[] pinIsOutput;
        private readonly bool[] pinInputEnabled;
        private readonly bool[] pullEnabled;
        private readonly bool[] externallyDriven;
        private readonly DoubleWordRegister configurationRegister;

        private enum Registers
        {
            Direction = 0x00,
            DirectionClear = 0x04,
            DirectionSet = 0x08,
            DirectionToggle = 0xC,
            Output = 0x10,
            OutputClear = 0x14,
            OutputSet = 0x18,
            OutputToggle = 0x1C,
            Input = 0x20,
            Control = 0x24,
            WriteConfiguration = 0x28,
            PeripheralMultiplexing = 0x2C,
            PinConfiguration = 0x40,
        }
    }
}