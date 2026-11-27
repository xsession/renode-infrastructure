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
    public class SAMD21_GPIO : BaseGPIOPort, IBytePeripheral, IDoubleWordPeripheral, IProvidesRegisterCollection<ByteRegisterCollection>, IKnownSize, IPinDriveSource
    {
        public SAMD21_GPIO(IMachine machine) : base(machine, NumberOfPins)
        {
            RegistersCollection = new ByteRegisterCollection(this);
            configurationRegister = new DoubleWordRegister(this);

            pinIsOutput = new bool[NumberOfPins];
            pinInputEnabled = new bool[NumberOfPins];
            pullEnabled = new bool[NumberOfPins];
            externallyDriven = new bool[NumberOfPins];
            outRegister = new bool[NumberOfPins];
            pmuxEnabled = new bool[NumberOfPins];
            peripheralDriven = new bool[Functions * NumberOfPins];
            peripheralLevel = new bool[Functions * NumberOfPins];
            pmux = new byte[NumberOfPins / 2];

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

        public override void Reset()
        {
            base.Reset();
            RegistersCollection.Reset();
            Array.Clear(outRegister, 0, outRegister.Length);
            Array.Clear(pmuxEnabled, 0, pmuxEnabled.Length);
            Array.Clear(pmux, 0, pmux.Length);
            Array.Clear(pinIsOutput, 0, pinIsOutput.Length);
        }

        public ByteRegisterCollection RegistersCollection { get; }

        /// <summary>(pin, level): the level of an input pin changed (for the EIC).</summary>
        public event Action<int, bool> InputChanged;

        public bool PinLevel(int number) => number >= 0 && number < NumberOfPins && InputLevel(number);

        public override void OnGPIO(int number, bool value)
        {
            if(number >= NumberOfPins && number < (1 + Functions) * NumberOfPins)
            {
                // inputs 32·(1 + f) + n: the output of peripheral function f (0 = A ... 8 = I; TC/TCC waveforms are E and
                // F) for pin n, which drives the pin while PINCFG.PMUXEN is set and PMUX selects f
                var slot = number - NumberOfPins;
                peripheralDriven[slot] = true;
                peripheralLevel[slot] = value;
                UpdatePin(slot % NumberOfPins);
                return;
            }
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

        /// <summary>Pin <paramref name="index"/>'s output: the OUT bit, or the multiplexed peripheral's output.</summary>
        private void UpdatePin(int index)
        {
            var slot = ((pmux[index / 2] >> ((index & 1) * 4)) & 0xF) * NumberOfPins + index;
            var level = pmuxEnabled[index] && slot < peripheralDriven.Length && peripheralDriven[slot] ? peripheralLevel[slot] : outRegister[index];
            if(Connections[index].IsSet != level)
            {
                Connections[index].Set(level);
            }
        }

        private void SetOut(int index, bool value)
        {
            outRegister[index] = value;
            UpdatePin(index);
            DriveChanged?.Invoke();
        }

        /// <summary>+1: the pin drives high, -1: drives low (DIR set), 0: input.</summary>
        public int PinDrive(int pin)
        {
            if(pin < 0 || pin >= NumberOfPins || !pinIsOutput[pin])
            {
                return 0;
            }
            return Connections[pin].IsSet ? 1 : -1;
        }

        public event Action DriveChanged;

        private void SetPmuxEnabled(int index, bool value)
        {
            pmuxEnabled[index] = value;
            UpdatePin(index);
        }

        public long Size => 0x80;

        public const int NumberOfPins = 32;
        private const int Functions = 9;

        private void DefineRegisters()
        {
            Registers.Direction.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"DIR[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => pinIsOutput[index * 8 + j],
                    writeCallback: (j, _, value) => { pinIsOutput[index * 8 + j] = value; DriveChanged?.Invoke(); });
            });

            Registers.DirectionClear.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"DIRCLR[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => pinIsOutput[index * 8 + j],
                    writeCallback: (j, _, value) => { if(value) { pinIsOutput[index * 8 + j] = false; DriveChanged?.Invoke(); } });
            });

            Registers.DirectionSet.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"DIRSET[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => pinIsOutput[index * 8 + j],
                    writeCallback: (j, _, value) => { if(value) { pinIsOutput[index * 8 + j] = true; DriveChanged?.Invoke(); } });
            });

            Registers.DirectionToggle.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"DIRTGL[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => pinIsOutput[index * 8 + j],
                    writeCallback: (j, _, value) => { if(value) { pinIsOutput[index * 8 + j] ^= true; DriveChanged?.Invoke(); } });
            });

            Registers.Output.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"OUT[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => outRegister[index * 8 + j],
                    writeCallback: (j, _, value) => SetOut(index * 8 + j, value));
            });

            Registers.OutputClear.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"OUTCLR[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => outRegister[index * 8 + j],
                    writeCallback: (j, _, value) => { if(value) SetOut(index * 8 + j, false); });
            });

            Registers.OutputSet.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"OUTSET[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => outRegister[index * 8 + j],
                    writeCallback: (j, _, value) => { if(value) SetOut(index * 8 + j, true); });
            });

            Registers.OutputToggle.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, name: $"OUTTGL[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => outRegister[index * 8 + j],
                    writeCallback: (j, _, value) => { if(value) SetOut(index * 8 + j, !outRegister[index * 8 + j]); });
            });

            Registers.Input.DefineMany(this, 4, (register, index) =>
            {
                register.WithFlags(0, 8, FieldMode.Read, name: $"IN[{(index + 1) * 8 - 1}:{index * 8}]",
                    valueProviderCallback: (j, _) => InputLevel(index * 8 + j));
            });

            configurationRegister
                .WithValueField(0, 16, out var pinMask, name: "PINMASK")
                .WithFlag(16, out var pinMuxEnable, name: "PMUXEN")
                .WithFlag(17, out var pinInputBuffer, name: "INEN")
                .WithFlag(18, out var pinPull, name: "PULLEN")
                .WithReservedBits(19, 3)
                .WithTaggedFlag("DRVSTR", 22)
                .WithReservedBits(23, 1)
                .WithValueField(24, 4, out var pinMux, name: "PMUX")
                .WithFlag(28, out var writePinMux, name: "WRPMUX")
                .WithReservedBits(29, 1)
                .WithFlag(30, out var writePinConfig, name: "WRPINCFG")
                .WithFlag(31, out var halfWordSelect, name: "HWSEL")
                .WithWriteCallback((_, __) =>
                {
                    var mask = pinMask.Value << (halfWordSelect.Value ? 16 : 0);
                    BitHelper.ForeachActiveBit(mask, index =>
                    {
                        if(writePinMux.Value)
                        {
                            var shift = (index & 1) * 4;
                            pmux[index / 2] = (byte)((pmux[index / 2] & ~(0xF << shift)) | ((int)pinMux.Value << shift));
                            UpdatePin(index);
                        }
                        if(writePinConfig.Value)
                        {
                            pinInputEnabled[index] = pinInputBuffer.Value;
                            pullEnabled[index] = pinPull.Value;
                            SetPmuxEnabled(index, pinMuxEnable.Value);
                        }
                    });
                });

            Registers.PeripheralMultiplexing.DefineMany(this, NumberOfPins / 2, (register, index) =>
            {
                register.WithValueField(0, 8, name: $"PMUX{index}",
                    valueProviderCallback: _ => pmux[index],
                    writeCallback: (_, value) =>
                    {
                        pmux[index] = (byte)value;
                        UpdatePin(2 * index);
                        UpdatePin(2 * index + 1);
                    });
            });

            Registers.PinConfiguration.DefineMany(this, NumberOfPins, (register, index) =>
            {
                register
                    .WithFlag(0, name: "PMUXEN",
                        valueProviderCallback: _ => pmuxEnabled[index],
                        writeCallback: (_, value) => SetPmuxEnabled(index, value))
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
        private readonly bool[] outRegister;
        private readonly bool[] pmuxEnabled;
        private readonly bool[] peripheralDriven;
        private readonly bool[] peripheralLevel;
        private readonly byte[] pmux;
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
            PeripheralMultiplexing = 0x30,
            PinConfiguration = 0x40,
        }
    }
}