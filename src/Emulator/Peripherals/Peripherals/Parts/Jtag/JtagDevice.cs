//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text.RegularExpressions;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// A programmable chip on a <see cref="JtagChain"/> by its part number: every FPGA, CPLD and configuration PROM
    /// openFPGALoader knows (<see cref="JtagParts"/>). It answers the programming tool as the chip does: its IDCODE,
    /// erase, load, status and, where the family has it, its internal flash. What it holds afterwards is
    /// <see cref="Configuration"/>. It does not run the design; embeddyn's FPGA models do that for the families whose
    /// configuration files can be read.
    /// An SPI flash registered at the device is its configuration flash: tools reach it as they do on a board, through
    /// the chip itself or through a bridge design (<see cref="JtagBridges"/>) loaded first, and the chip configures
    /// itself from it.
    /// </summary>
    public class JtagDevice : NullRegistrationPointPeripheralContainer<ISPIPeripheral>
    {
        public JtagDevice(IMachine machine, string part, uint idcode = 0) : base(machine)
        {
            Part = JtagPart.Find(part, idcode);
            if(idcode == 0)
            {
                idcode = Part.IdCode;
            }
            Spi = new SpiPins(() => RegisteredPeripheral);
            logic = JtagFamily.Create(this, idcode);
            Name = part;
        }

        public JtagPart Part { get; }
        public string Name { get; }
        public string Family => Part.Family;
        public string Maker => Part.Maker;
        public uint IdCode => logic.IdCode;
        /// <summary>The ports the chip puts into the chain, the one nearest to TDI first.</summary>
        public IEnumerable<JtagTap> Taps => logic.Taps;
        public SpiPins Spi { get; }
        public bool HasFlash => RegisteredPeripheral != null;

        /// <summary>The chip holds a complete design (DONE is high).</summary>
        public bool Configured { get; private set; }
        /// <summary>Why the last configuration was refused; empty when it was not.</summary>
        public string Problem { get; set; } = "";
        /// <summary>The configuration data, as the file has it (without the file's header).</summary>
        public byte[] Configuration { get; private set; } = new byte[0];
        public int ConfigurationBytes => Configuration.Length;
        public int Loads { get; private set; }
        /// <summary>The bridge design the chip holds, e.g. spiOverJtag_xc7a35t; empty for any other design.</summary>
        public string Bridge { get; private set; } = "";
        /// <summary>Take every design for a bridge: for a bridge file this emulation does not know.</summary>
        public bool AnyBridge { get; set; }
        /// <summary>The protocol of Xilinx bridges: 1, or 2 with a start bit and a length. The bridge files of the
        /// Spartan-6 are older than protocol 2 (plain logic without a register), so it starts with 1.</summary>
        public int BridgeVersion
        {
            get => bridgeVersion ?? (Family.Equals("spartan6", StringComparison.OrdinalIgnoreCase) ? 1 : 2);
            set => bridgeVersion = value;
        }

        /// <summary>Runs each time the chip is configured or cleared.</summary>
        public event Action<bool> ConfigurationChanged;

        public override void Reset()
        {
            logic.PowerOn();
        }

        public void SaveConfiguration(string path) => File.WriteAllBytes(path, Configuration);

        /// <summary>The internal flash, PROM or CPLD cells of families that have them.</summary>
        public void SaveCells(string path) => File.WriteAllBytes(path, logic.Cells ?? throw new RecoverableException($"The {Name} has no internal flash"));

        /// <summary>What the family's logic has to say about itself.</summary>
        public string Status => logic.Describe();

        public void Configure(byte[] data)
        {
            Configuration = data;
            Problem = "";
            Loads++;
            Bridge = JtagBridges.All.TryGetValue(Fingerprint(data), out var name) ? name : AnyBridge ? "bridge" : "";
            Configured = true;
            this.Log(LogLevel.Info, "{0} configured with {1} bytes{2}", Name, data.Length, Bridge == "" ? "" : $", {Bridge}");
            ConfigurationChanged?.Invoke(true);
        }

        public void Refuse(string problem)
        {
            Problem = problem;
            this.Log(LogLevel.Warning, "{0} refuses the configuration: {1}", Name, problem);
        }

        public void Clear()
        {
            var was = Configured;
            Configured = false;
            Bridge = "";
            if(was)
            {
                ConfigurationChanged?.Invoke(false);
            }
        }

        public static string Fingerprint(byte[] data)
        {
            int from = 0, to = data.Length;
            foreach(var fill in new byte[] { 0xFF, 0x00, 0xFF })
            {
                while(from < to && data[from] == fill)
                {
                    from++;
                }
                while(to > from && data[to - 1] == fill)
                {
                    to--;
                }
            }
            using(var sha = SHA1.Create())
            {
                return BitConverter.ToString(sha.ComputeHash(data, from, to - from), 0, 8).Replace("-", "").ToLowerInvariant();
            }
        }

        private readonly JtagFamily logic;
        private int? bridgeVersion;
    }

    /// <summary>
    /// The logic of one family. A class in this assembly (or one the monitor includes) with a static
    /// <c>string[] Families</c> takes the parts of these families: "maker" or "maker/family", the longest match wins.
    /// Its constructor is (JtagDevice device, uint idcode).
    /// </summary>
    public abstract class JtagFamily : JtagTap
    {
        protected JtagFamily(JtagDevice device, uint idcode, int irLength = 0) : base(irLength == 0 ? device.Part.IrLength : irLength, idcode)
        {
            Device = device;
        }

        public virtual IEnumerable<JtagTap> Taps => new JtagTap[] { this };

        public virtual void PowerOn()
        {
        }

        public virtual byte[] Cells => null;

        public virtual string Describe() => Device.Configured ? "configured" : "empty";

        protected readonly JtagDevice Device;

        public static JtagFamily Create(JtagDevice device, uint idcode)
        {
            Type best = null;
            var length = -1;
            foreach(var type in AppDomain.CurrentDomain.GetAssemblies().SelectMany(Types).Where(t => t.IsSubclassOf(typeof(JtagFamily)) && !t.IsAbstract))
            {
                var families = (string[])type.GetField("Families")?.GetValue(null) ?? new string[0];
                foreach(var name in families)
                {
                    var own = $"{device.Part.Maker}/{device.Part.Family}".ToLowerInvariant();
                    if(name.Length >= length && own.StartsWith(name.ToLowerInvariant(), StringComparison.Ordinal))
                    {
                        best = type;
                        length = name.Length;
                    }
                }
            }
            return best == null ? new PlainFamily(device, idcode) : (JtagFamily)Activator.CreateInstance(best, device, idcode);
        }

        private static IEnumerable<Type> Types(System.Reflection.Assembly assembly)
        {
            try
            {
                return assembly.GetTypes();
            }
            catch(System.Reflection.ReflectionTypeLoadException e)
            {
                return e.Types.Where(t => t != null);
            }
        }

        /// <summary>A part that is only identified.</summary>
        private class PlainFamily : JtagFamily
        {
            public PlainFamily(JtagDevice device, uint idcode) : base(device, idcode)
            {
                device.Log(LogLevel.Warning, "{0}: only its IDCODE is emulated", device.Part.Names[0]);
            }
        }
    }

    public class JtagPart
    {
        public JtagPart(uint idcode, string maker, string family, int irLength, params string[] names)
        {
            IdCode = idcode;
            Maker = maker;
            Family = family;
            IrLength = irLength;
            Names = names;
        }

        public uint IdCode { get; }
        public string Maker { get; }
        public string Family { get; }
        public int IrLength { get; }
        public string[] Names { get; }

        /// <summary>The part of a number as printed on the chip: xc7a100tfgg484 is the xc7a100.</summary>
        public static JtagPart Find(string part, uint idcode = 0)
        {
            var wanted = Plain(part);
            JtagPart best = null;
            var length = 0;
            foreach(var row in JtagParts.All)
            {
                foreach(var name in row.Names)
                {
                    var own = Plain(name);
                    var fits = own.Length > length && Regex.IsMatch(wanted, "^" + Regex.Escape(own).Replace("\\*", "."));
                    if((fits && (idcode == 0 || Same(row.IdCode, idcode))) || (fits && idcode != 0 && best == null))
                    {
                        best = row;
                        length = own.Length;
                    }
                }
            }
            if(best == null && idcode != 0)
            {
                best = JtagParts.All.FirstOrDefault(r => Same(r.IdCode, idcode));
            }
            return best ?? throw new ConstructionException($"No programmable chip {part}; embeddyn's component store lists them");
        }

        /// <summary>The same IDCODE but for the revision in its highest four bits.</summary>
        private static bool Same(uint one, uint other) => (one & 0x0FFFFFFF) == (other & 0x0FFFFFFF);

        private static string Plain(string text) => Regex.Replace(text.ToUpperInvariant(), "[^A-Z0-9*]", "");
    }

    /// <summary>The SPI pins of a chip that moves single bits to the flash on its board.</summary>
    public class SpiPins
    {
        public SpiPins(Func<ISPIPeripheral> flash)
        {
            this.flash = flash;
        }

        /// <summary>Chip select goes low.</summary>
        public void Select()
        {
            Release();
            selected = true;
        }

        /// <summary>One clock: a bit to the flash (the highest of a byte first), the flash's bit back.</summary>
        public bool Bit(bool output)
        {
            var device = flash();
            if(!selected || device == null)
            {
                return true;                                // the line is pulled up
            }
            if(count == 0)
            {
                incoming = (device as ISPIPreview)?.Preview() ?? answer;
            }
            var bit = (incoming & 0x80 >> count) != 0;
            outgoing = outgoing << 1 | (output ? 1 : 0);
            if(++count == 8)
            {
                answer = device.Transmit((byte)outgoing);
                count = outgoing = 0;
            }
            return bit;
        }

        public byte Byte(byte output)
        {
            return flash()?.Transmit(output) ?? 0xFF;
        }

        /// <summary>Chip select goes high.</summary>
        public void Release()
        {
            if(selected)
            {
                flash()?.FinishTransmission();
            }
            selected = false;
            count = outgoing = 0;
        }

        /// <summary>Read from the flash as a chip does that configures itself.</summary>
        public byte[] Read(long address, int length)
        {
            var bytes = new byte[length];
            if(flash() == null)
            {
                return bytes;
            }
            Select();
            foreach(var value in address > 0xFFFFFF ? new byte[] { 0x13, (byte)(address >> 24) } : new byte[] { 0x03 })
            {
                Byte(value);
            }
            Byte((byte)(address >> 16));
            Byte((byte)(address >> 8));
            Byte((byte)address);
            for(var i = 0; i < length; i++)
            {
                bytes[i] = Byte(0);
            }
            Release();
            return bytes;
        }

        private readonly Func<ISPIPeripheral> flash;
        private bool selected;
        private int count, outgoing;
        private byte incoming, answer;
    }
}
