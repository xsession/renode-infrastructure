//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.AVR;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.PIC
{
    /// <summary>
    /// The A/D converter: 10 bits, or 8 on parts with one result register. Inputs are voltages, set with <see cref="SetVoltage"/>.
    /// </summary>
    public class PIC_ADC : IPeripheral, Parts.IAnalogInputs
    {
        /// <param name="ports">Ports with analog pins, to tell them which pins the converter's registers make analog.</param>
        /// <param name="inputs">Internal channels: "29:temperature 30:dac 31:reference".</param>
        /// <param name="family">How pins and references are selected: "pcfg8" (PIC16F87x), "pcfg4" (PIC18Fxx2x), "ansel" (PIC12F675) or "" (ANSELx).</param>
        public PIC_ADC(IMachine machine, PIC_DataSpace dataspace, string family = "", string ports = "A", string inputs = "")
        {
            sfr = dataspace;
            this.family = family;
            go = sfr.Field("GO_nDONE");
            on = sfr.Field("ADON");
            channel = sfr.Field("CHS");
            rightJustified = sfr.Field("ADFM");
            configuration = sfr.Field("PCFG");
            positive = sfr.Field("ADPREF");
            voltageConfiguration = sfr.Field("VCFG");
            clockSelect = sfr.Field("ADCS");
            clockSelect2 = sfr.Field("ADCS2");
            acquisition = sfr.Field("ACQT");
            fixedReference = sfr.Field("ADFVR");
            flag = sfr.Field("ADIF");
            resultHigh = sfr.Register("ADRESH", "ADRES");
            resultLow = sfr.Register("ADRESL");
            foreach(var item in inputs.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var p = item.Split(':');
                internals[int.Parse(p[0])] = p[1];
            }
            done = sfr.Clock.NewAlarm("adc", OnDone);
            go.Register.Written += (o, v) =>
            {
                if(!on.IsSet)
                {
                    go.Value = 0;
                }
                if(!go.IsSet)
                {
                    done.Cancel();
                }
                else if(!done.Pending)
                {
                    Start();
                }
            };
            var selectors = new[] { configuration.Register, family == "ansel" ? sfr.Register("ANSEL") : null, family == "ansel" ? sfr.Register("CMCON") : null }.Where(r => r != null).ToArray();
            if(family != "")
            {
                foreach(var letter in ports.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries))
                {
                    sfr.WithPin(letter + "0", (port, _) =>
                    {
                        port.AnalogChannels = AnalogChannels;
                        foreach(var s in selectors)
                        {
                            s.Written += (o, v) => port.Refresh();
                        }
                    });
                }
            }
            sfr.WasReset += done.Cancel;
        }

        /// <summary>VDD in volts.</summary>
        public double Supply { get; set; } = 5.0;

        /// <summary>The voltage at the VREF+ pin.</summary>
        public double ExternalReference { get; set; } = 5.0;

        /// <summary>The voltage at the VREF- pin.</summary>
        public double NegativeReference { get; set; }

        /// <summary>Die temperature in degrees Celsius.</summary>
        public double Temperature { get; set; } = 25.0;

        public void SetVoltage(int channel, double volts)
        {
            if(channel >= 0 && channel < voltages.Length)
            {
                voltages[channel] = volts;
            }
        }

        public double GetVoltage(int channel)
        {
            return channel >= 0 && channel < voltages.Length ? voltages[channel] : 0;
        }

        /// <summary>Starts a conversion, as the special event of a CCP module does.</summary>
        public void Trigger()
        {
            if(on.IsSet && !done.Pending)
            {
                go.Value = 1;
                Start();
            }
        }

        public void Reset()
        {
        }

        private int AnalogChannels()
        {
            switch(family)
            {
            case "pcfg8": return pcfg8[configuration.Value];
            case "pcfg4": return (1 << Math.Min(13, 15 - configuration.Value)) - 1;
            case "ansel":
            {
                var mode = sfr.Field("CM").Value;
                return sfr.Field("ANSEL.ANS").Value | (mode == 7 ? 0 : mode == 3 || mode == 4 ? 2 : 3);
            }
            default: return 0;
            }
        }

        private void Start()
        {
            // ADCS: 2, 8, 32 cycles, RC; with the third bit 4, 16, 64, RC
            var select = clockSelect.Value & 3 | (clockSelect2.Exists ? clockSelect2.Value << 2 : clockSelect.Value & 4);
            var bit = (select & 3) == 3 ? (ulong)Math.Max(1, sfr.Clock.Frequency * 1.6e-6) : new ulong[] { 2, 8, 32, 0, 4, 16, 64 }[select];
            var acquire = new ulong[] { 0, 2, 4, 6, 8, 12, 16, 20 }[acquisition.Value];
            done.In((resultLow == null ? 9UL : 11) * bit + acquire * bit + bit / 2);
        }

        private void OnDone()
        {
            go.Value = 0;
            double high = Supply, low = 0;
            if(family == "pcfg8")
            {
                var c = configuration.Value;
                if(c == 1 || c == 3 || c == 5 || c == 8 || (c >= 10 && c != 14))
                {
                    high = ExternalReference;
                }
                if(c == 8 || c == 11 || c == 12 || c == 13 || c == 15)
                {
                    low = NegativeReference;
                }
            }
            else if(voltageConfiguration.Exists)
            {
                high = (voltageConfiguration.Value & 1) != 0 ? ExternalReference : Supply;
                low = (voltageConfiguration.Value & 2) != 0 ? NegativeReference : 0;
            }
            else if(positive.Exists)
            {
                high = positive.Value == 2 ? ExternalReference : positive.Value == 3 ? Fixed : Supply;
            }
            var n = channel.Value;
            var v = GetVoltage(n);
            if(internals.TryGetValue(n, out var name))
            {
                // the temperature indicator is four diode drops below VDD in its high range
                v = name == "reference" ? Fixed : name == "temperature" ? Supply - 4 * (0.659 - 0.00132 * (Temperature + 40)) : name == "dac" ? Supply * sfr.Field("DACR").Value / 32 : 0;
            }
            var steps = resultLow == null ? 256 : 1024;
            var code = high <= low ? 0 : (int)Math.Max(0, Math.Min(steps - 1, Math.Floor((v - low) / (high - low) * steps)));
            if(resultLow == null)
            {
                resultHigh.Value = (byte)code;
            }
            else
            {
                if(!rightJustified.IsSet)
                {
                    code <<= 6;
                }
                resultHigh.Value = (byte)(code >> 8);
                resultLow.Value = (byte)code;
            }
            sfr.Raise(flag);
        }

        private double Fixed => fixedReference.Value == 0 ? 0 : 1.024 * (1 << (fixedReference.Value - 1));

        private static readonly int[] pcfg8 = { 0xFF, 0xFF, 0x1F, 0x1F, 0x0B, 0x0B, 0, 0, 0xFF, 0x3F, 0x3F, 0x3F, 0x1F, 0x0F, 0x01, 0x0D };

        private readonly PIC_DataSpace sfr;
        private readonly string family;
        private readonly PICField go, on, channel, rightJustified, configuration, positive, voltageConfiguration, clockSelect, clockSelect2, acquisition, fixedReference, flag;
        private readonly PICRegister resultHigh, resultLow;
        private readonly CycleClock.Alarm done;
        private readonly Dictionary<int, string> internals = new Dictionary<int, string>();
        private readonly double[] voltages = new double[32];
    }

    /// <summary>
    /// Data EEPROM and writing the program memory: EECON1/EECON2 or PMCON1/PMCON2, and the PIC18's table writes.
    /// The memories themselves are on the bus, where a HEX file loads them too.
    /// </summary>
    public class PIC_NVM : IPeripheral
    {
        /// <param name="eeprom">Bus address of the data EEPROM, 0 if the chip has none; two bytes per byte except on the PIC18.</param>
        /// <param name="row">Program memory write latches in words (PIC18: bytes).</param>
        /// <param name="erase">Words (bytes) erased at once; 0: a write erases by itself.</param>
        public PIC_NVM(IMachine machine, PIC_DataSpace dataspace, uint eeprom = 0, uint eepromSize = 0, uint row = 1, uint erase = 0, uint words = 0)
        {
            bus = machine.SystemBus;
            sfr = dataspace;
            this.eeprom = eeprom;
            this.eepromSize = eepromSize;
            this.row = row;
            this.erase = erase;
            this.words = words;
            is18 = sfr.CPU is CPU.PIC18;
            control = sfr.Register("EECON1", "PMCON1");
            key = sfr.Register("EECON2", "PMCON2");
            var n = control.Name;
            read = sfr.Field(n + ".RD");
            write = sfr.Field(n + ".WR");
            enable = sfr.Field(n + ".WREN");
            program = sfr.Field(n + ".EEPGD");
            configuration = sfr.Field(n + ".CFGS");
            free = sfr.Field(n + ".FREE");
            latchOnly = sfr.Field(n + ".LWLO");
            flag = sfr.Field("EEIF");
            dataLow = sfr.Register("EEDATA", "EEDATL", "PMDATL");
            dataHigh = sfr.Register("EEDATH", "PMDATH");
            addressLow = sfr.Register("EEADR", "EEADRL", "PMADRL");
            addressHigh = sfr.Register("EEADRH", "PMADRH");
            latches = new ushort[Math.Max(1, row)];
            done = sfr.Clock.NewAlarm("nvm", () =>
            {
                write.Value = 0;
                if(flag.Exists)
                {
                    sfr.Raise(flag);
                }
            });
            key.Reading = () => 0;
            key.Written = (o, v) => unlocked = v == 0xAA && unlocked == 1 ? 2 : v == 0x55 ? 1 : 0;
            control.Written = OnControl;
            if(is18)
            {
                sfr.TableWrite += (address, v) => latches[address % row] = v;
            }
            sfr.WasReset += () =>
            {
                done.Cancel();
                unlocked = 0;
                ClearLatches();
            };
            ClearLatches();
        }

        public void Reset()
        {
        }

        private void OnControl(byte o, byte v)
        {
            if(read.IsSet)
            {
                read.Value = 0;
                Read();
            }
            if(!write.IsSet || done.Pending)
            {
                return;
            }
            if(write.In(o) != 0)
            {
                return;
            }
            if(!enable.IsSet || unlocked != 2)
            {
                write.Value = 0;
                if(enable.IsSet)
                {
                    this.Log(LogLevel.Warning, "Write to non-volatile memory without the 0x55, 0xAA sequence: ignored");
                }
                return;
            }
            unlocked = 0;
            if(ToProgram)
            {
                WriteProgram();
            }
            else if(eepromSize > 0)
            {
                bus.WriteByte(eeprom + Address % eepromSize * Unit, dataLow.Value);
                done.In((ulong)(sfr.Clock.Frequency * 0.004));
            }
        }

        private void Read()
        {
            if(ToProgram)
            {
                var a = Address;
                var value = !is18 && configuration.IsSet ? bus.ReadWord(0x10000 + 2 * (a & 15)) : bus.ReadWord(2 * (a % Math.Max(1, words)));
                dataLow.Value = (byte)value;
                if(dataHigh != null)
                {
                    dataHigh.Value = (byte)(value >> 8 & 0x3F);
                }
            }
            else if(eepromSize > 0)
            {
                dataLow.Value = bus.ReadByte(eeprom + Address % eepromSize * Unit);
            }
        }

        private void WriteProgram()
        {
            if(is18)
            {
                var pointer = sfr.CPU.Peek(0x10001);
                if(configuration.IsSet)
                {
                    bus.WriteByte(pointer, (byte)latches[pointer % row]);
                }
                else if(free.IsSet)
                {
                    for(var i = 0u; i < erase; i++)
                    {
                        bus.WriteByte((pointer & ~(erase - 1)) + i, 0xFF);
                    }
                }
                else
                {
                    for(var i = 0u; i < row; i++)
                    {
                        var a = (pointer & ~(row - 1)) + i;
                        bus.WriteByte(a, (byte)(bus.ReadByte(a) & latches[i]));
                    }
                }
                if(!free.IsSet)
                {
                    ClearLatches();
                }
                free.Value = 0;
            }
            else if(free.IsSet)
            {
                var start = Address % words & ~(erase - 1);
                for(var i = 0u; i < erase; i++)
                {
                    bus.WriteWord(2 * (start + i), 0x3FFF);
                }
                free.Value = 0;
            }
            else
            {
                latches[Address % row] = (ushort)(dataHigh.Value << 8 | dataLow.Value);
                if(latchOnly.IsSet || (!latchOnly.Exists && Address % row != row - 1))
                {
                    write.Value = 0;
                    return;
                }
                var start = Address % words & ~(row - 1);
                for(var i = 0u; i < row; i++)
                {
                    var old = latchOnly.Exists ? bus.ReadWord(2 * (start + i)) : (ushort)0x3FFF;
                    bus.WriteWord(2 * (start + i), (ushort)(old & latches[i]));
                }
                ClearLatches();
            }
            // the processor waits
            write.Value = 0;
            if(flag.Exists)
            {
                sfr.Raise(flag);
            }
        }

        private void ClearLatches()
        {
            for(var i = 0; i < latches.Length; i++)
            {
                latches[i] = is18 ? (ushort)0xFF : (ushort)0x3FFF;
            }
        }

        private bool ToProgram => program.IsSet || configuration.IsSet || (!program.Exists && eepromSize == 0);
        private uint Address => (uint)((addressHigh?.Value & 0x7F) << 8 ?? 0) | addressLow.Value;
        private uint Unit => is18 ? 1u : 2;

        private readonly IBusController bus;
        private readonly PIC_DataSpace sfr;
        private readonly uint eeprom, eepromSize, row, erase, words;
        private readonly bool is18;
        private readonly PICRegister control, key, dataLow, dataHigh, addressLow, addressHigh;
        private readonly PICField read, write, enable, program, configuration, free, latchOnly, flag;
        private readonly CycleClock.Alarm done;
        private readonly ushort[] latches;
        private int unlocked;
    }
}
