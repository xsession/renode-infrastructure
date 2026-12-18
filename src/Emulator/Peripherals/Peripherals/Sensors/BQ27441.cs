//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Texas Instruments BQ27441-G1 fuel gauge, I2C 0x55 (bq27441-G1 data sheet and technical reference; SparkFun BQ27441
    /// library, whose definitions give the command codes). The first byte of a write is a command code; words are low byte
    /// first and a read goes on to the following codes.
    /// <list type="bullet">
    /// <item>Standard commands: 00 Control, 02 temperature (0.1 K), 04 voltage (mV), 06 Flags, 08 nominal available, 0A full
    /// available, 0C remaining, 0E full charge capacity (mAh), 10 average current (mA, signed), 12 standby, 14 max load current,
    /// 18 average power (mW, signed), 1C state of charge (%), 1E internal temperature, 20 state of health (%), 28-2E
    /// unfiltered/filtered capacities, 30 unfiltered SOC. Extended: 3A OpConfig, 3C design capacity, 3E DataClass, 3F
    /// DataBlock, 40-5F BlockData, 60 BlockDataChecksum, 61 BlockDataControl.</item>
    /// <item>Control: a subcommand written as a word to 00-01, its answer read at 00-01. 0000 CONTROL_STATUS (SS 13 sealed,
    /// INITCOMP 7), 0001 DEVICE_TYPE (0x0421), 0013 SET_CFGUPDATE (Flags CFGUPMODE, only unsealed), 0042 SOFT_RESET (leaves
    /// the configuration update: CFGUPMODE and ITPOR clear), 0041 RESET (as power-on), 0020 SEALED, 0043 EXIT_CFGUPDATE.
    /// The unseal key 0x8000 written twice unseals.</item>
    /// <item>Data memory (unsealed): 00 written to 61, the class to 3E, the 32-byte block to 3F; 40-5F hold the block and 60
    /// its checksum, 255 minus the sum of the 32 bytes. Writing the right checksum to 60 in CONFIG UPDATE mode commits the
    /// block; a wrong one is ignored. Class 82 (State) offset 10 is the design capacity, high byte first (read back at 3C).</item>
    /// <item>The data memory does not survive power-on or RESET (that is what ITPOR tells, and why the SparkFun examples
    /// configure when it is set).</item>
    /// <item>Flags: OT 15, UT 14, FC 9 (at 100 %), CHG 8, ITPOR 5 (after power-on and RESET), CFGUPMODE 4, BAT_DET 3,
    /// DSG 0 (while the current is negative).</item>
    /// </list>
    /// Not from the sources opened, so chosen here and flagged: the gauge starts sealed; the design capacity and the other
    /// data-memory bytes start at 0 (<see cref="DesignCapacity"/> can be set); the firmware version reads 0; SOC1/SOCF, the
    /// GPOUT pin, hibernate, the Impedance Track estimate (SOC is <see cref="Charge"/>, remaining capacity Charge × design
    /// capacity), OT/UT thresholds (85 °C / 0 °C stand-ins) are not modelled as the gauge does them.
    /// </summary>
    [Chip("BQ27441", 0x55)]
    public class BQ27441 : SensorChip
    {
        public BQ27441(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("V", 2.5, 4.5)] public double Voltage { get; set; } = 3.8;
        [Measures("%", 0, 100)] public double Charge { get; set; } = 60;
        [Measures("mA", -2000, 2000)] public double Current { get; set; } = -100;
        [Measures("degC", -20, 60)] public double Temperature { get; set; } = 25;

        public bool BatteryPresent { get; set; } = true;

        public int DesignCapacity
        {
            get => memory[82][10] << 8 | memory[82][11];
            set
            {
                memory[82][10] = (byte)(value >> 8);
                memory[82][11] = (byte)value;
            }
        }

        public bool Sealed => sealedState;

        public bool ConfigUpdate => configUpdate;

        public override void Write(byte[] data)
        {
            foreach(var value in data)
            {
                if(!addressed)
                {
                    pointer = value;
                    addressed = true;
                    continue;
                }
                Store(pointer, value);
                pointer = pointer + 1 & 0xFF;
            }
        }

        public override byte[] Read(int count = 1)
        {
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = Load(pointer);
                pointer = pointer + 1 & 0xFF;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            if(controlLow >= 0 && controlHigh >= 0)
            {
                Subcommand(controlLow | controlHigh << 8);
            }
            controlLow = controlHigh = -1;
            addressed = false;                                  // the command code stays for reads after a STOP
        }

        protected override void PowerOn()
        {
            foreach(var block in memory.Keys)
            {
                Array.Clear(memory[block], 0, memory[block].Length);
            }
            memory[82] = new byte[64];
            Array.Clear(buffer, 0, buffer.Length);
            sealedState = true;
            unsealHalf = false;
            configUpdate = false;
            itpor = true;
            controlAnswer = 0;
            dataClass = 0;
            dataBlock = 0;
            opConfig = 0;
            pointer = 0;
            controlLow = controlHigh = -1;
            addressed = false;
        }

        protected override void Sample()
        {
        }

        private void Store(int register, byte value)
        {
            if(register == 0x00)
            {
                controlLow = value;
                return;
            }
            if(register == 0x01)
            {
                controlHigh = value;
                return;
            }
            if(sealedState)
            {
                return;
            }
            switch(register)
            {
            case 0x3E:
                dataClass = value;
                dataBlock = 0;
                Fetch();
                return;
            case 0x3F:
                dataBlock = value;
                Fetch();
                return;
            case 0x60:
                if(value == Checksum() && configUpdate)
                {
                    Commit();
                }
                else if(value != Checksum())
                {
                    this.Log(LogLevel.Warning, "Wrong block checksum 0x{0:X2} (0x{1:X2})", value, Checksum());
                }
                return;
            case 0x61:
                return;
            }
            if(register >= 0x40 && register < 0x60)
            {
                buffer[register - 0x40] = value;
            }
        }

        private byte Load(int register)
        {
            if(register >= 0x40 && register < 0x60)
            {
                return sealedState ? (byte)0 : buffer[register - 0x40];
            }
            if(register == 0x60)
            {
                return Checksum();
            }
            if(register == 0x3E)
            {
                return (byte)dataClass;
            }
            if(register == 0x3F)
            {
                return (byte)dataBlock;
            }
            var word = Word(register & 0xFE);
            return (byte)((register & 1) == 0 ? word : word >> 8);
        }

        private int Word(int register)
        {
            var capacity = DesignCapacity;
            var remaining = (int)Math.Round(Clamp(Charge, 0, 100) / 100.0 * capacity);
            switch(register)
            {
            case 0x00: return controlAnswer;
            case 0x02: return Unsigned((Temperature + 273.15) * 10, 16);
            case 0x04: return Unsigned(Voltage * 1000, 16);
            case 0x06: return Flags();
            case 0x08: case 0x0A: case 0x0C: case 0x28: case 0x2A: return remaining;
            case 0x0E: case 0x2C: case 0x2E: return capacity;
            case 0x10: return Signed(Current, 16);
            case 0x18: return Signed(Current * Voltage, 16);
            case 0x1C: case 0x30: return Unsigned(Math.Round(Charge), 16);
            case 0x1E: return Unsigned((Temperature + 273.15) * 10, 16);
            case 0x20: return 100;
            case 0x3A: return opConfig;
            case 0x3C: return capacity;
            default: return 0;
            }
        }

        private int Flags()
        {
            var flags = 0;
            flags |= Temperature >= 85 ? 0x8000 : 0;
            flags |= Temperature <= 0 ? 0x4000 : 0;
            flags |= Charge >= 100 ? 0x0200 : 0;
            flags |= Current > 0 ? 0x0100 : 0;
            flags |= itpor ? 0x0020 : 0;
            flags |= configUpdate ? 0x0010 : 0;
            flags |= BatteryPresent ? 0x0008 : 0;
            flags |= Current < 0 ? 0x0001 : 0;
            return flags;
        }

        private void Subcommand(int command)
        {
            if(command == 0x8000)
            {
                if(unsealHalf)
                {
                    sealedState = false;
                }
                unsealHalf = !unsealHalf;
                return;
            }
            unsealHalf = false;
            switch(command)
            {
            case 0x0000:
                controlAnswer = (sealedState ? 0x2000 : 0) | 0x0080;
                break;
            case 0x0001:
                controlAnswer = 0x0421;
                break;
            case 0x0002:
                controlAnswer = 0;
                break;
            case 0x0013:
                if(!sealedState)
                {
                    configUpdate = true;
                }
                break;
            case 0x0020:
                sealedState = true;
                break;
            case 0x0041:
                if(!sealedState)
                {
                    PowerOn();                                  // ITPOR again: the configuration is gone
                }
                break;
            case 0x0042:
            case 0x0043:
                if(configUpdate)
                {
                    configUpdate = false;
                    itpor = false;
                }
                break;
            default:
                this.Log(LogLevel.Debug, "Control subcommand 0x{0:X4} not modelled", command);
                break;
            }
        }

        private byte[] Block(int dataClassId)
        {
            if(!memory.TryGetValue(dataClassId, out var block))
            {
                block = new byte[64];
                memory[dataClassId] = block;
            }
            return block;
        }

        private void Fetch()
        {
            var block = Block(dataClass);
            for(var i = 0; i < 32; i++)
            {
                var at = dataBlock * 32 + i;
                buffer[i] = at < block.Length ? block[at] : (byte)0;
            }
        }

        private void Commit()
        {
            var block = Block(dataClass);
            for(var i = 0; i < 32 && dataBlock * 32 + i < block.Length; i++)
            {
                block[dataBlock * 32 + i] = buffer[i];
            }
        }

        private byte Checksum()
        {
            var sum = 0;
            foreach(var b in buffer)
            {
                sum += b;
            }
            return (byte)(255 - (sum & 0xFF));
        }

        private readonly System.Collections.Generic.Dictionary<int, byte[]> memory = new System.Collections.Generic.Dictionary<int, byte[]> { [82] = new byte[64] };
        private readonly byte[] buffer = new byte[32];
        private bool sealedState, unsealHalf, configUpdate, itpor, addressed;
        private int controlAnswer, dataClass, dataBlock, opConfig, pointer, controlLow, controlHigh;
    }
}
