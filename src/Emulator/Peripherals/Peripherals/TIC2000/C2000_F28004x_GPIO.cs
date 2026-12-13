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
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// F28004x GPIO control (0x7C00, 0x40 words per port: A, B and H) and data registers (0x7F00, 8 words per port),
    /// registered as one block of 0x340 words at 0x7C00.
    ///
    /// Connection numbers (both directions): 0-59 the pins GPIO0-59, 224-247 the analog pins that can be used as
    /// digital inputs (AIO), 256 + s peripheral signal s (<see cref="Signals"/>). The function of a pin is
    /// 4 x GPyGMUX + GPyMUX (0, 4, 8, 12: GPIO) as in TI's pin table. A peripheral output drives every pin that
    /// selects it; a peripheral input follows its pin (through GPyINV). Input qualification (GPyQSEL, GPyCTRL) delays changes,
    /// GPyPUD = 0 pulls undriven inputs up, GPyODR makes outputs open drain (a 1 releases the pin to the outside
    /// level). Analog pins read 0 while GPHAMSEL is set (reset state). Control registers need EALLOW.
    /// </summary>
    public class C2000_F28004x_GPIO : C2000_Peripheral, IGPIOReceiver, INumberedGPIOOutput
    {
        public C2000_F28004x_GPIO(IMachine machine, C2000_F28004x_SysCtrl sysctrl = null) : base(machine, 0x340)
        {
            this.sysctrl = sysctrl;
            foreach(var entry in MuxTable)
            {
                var functions = new string[16];
                foreach(var item in entry.Value.Split(' '))
                {
                    var p = item.Split(':');
                    functions[int.Parse(p[0])] = p[1];
                }
                mux[entry.Key] = functions;
            }
            var c = new Dictionary<int, IGPIO>();
            foreach(var pin in AllPins)
            {
                c[pin] = new GPIO();
            }
            for(var s = 0; s < Signals.Length; s++)
            {
                c[FirstSignal + s] = new GPIO();
                signalIndex[Signals[s]] = s;
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Peripheral signal names; signal s is connection 256 + s.</summary>
        public static readonly string[] Signals = MakeSignals();

        public const int FirstSignal = 256;
        public const int FirstDirection = 1000;

        /// <summary>A pin's level changed (pin, level after qualification and inversion).</summary>
        public event Action<int, bool> PinChanged;

        /// <summary>Input level of a pin (after GPyINV), false for a pin that does not exist.</summary>
        public bool PinLevel(int pin) => pin >= 0 && pin < 256 && input[pin];

        /// <summary>Connection number of a peripheral signal, for scripts.</summary>
        public int SignalNumber(string name) => signalIndex.TryGetValue(name, out var s) ? FirstSignal + s : -1;

        /// <summary>A bidirectional signal that its peripheral drives (eCAP is not muxed here; EQEP strobe/index outputs).</summary>
        public void SetSignalDirection(string signal, bool output)
        {
            if(output ? driven.Add(signal) : driven.Remove(signal))
            {
                UpdateAll();
            }
        }

        public override void Reset()
        {
            for(var p = 0; p < 8; p++)
            {
                Array.Clear(ctrl[p], 0, 0x40);
                ctrl[p][Pud] = ctrl[p][Pud + 1] = 0xFFFF;
                latch[p] = 0;
            }
            // JTAG pins TDI and TDO start in their JTAG function, the analog pins in analog mode
            SetFields(35, 3, 3);
            SetFields(37, 3, 3);
            ctrl[7][Amsel] = ctrl[7][Amsel + 1] = 0xFFFF;
            ctrl[0][Amsel + 1] = 0x00C0;       // GPIO22, 23: DC-DC pins
            Array.Clear(external, 0, external.Length);
            Array.Clear(qualified, 0, qualified.Length);
            foreach(var t in qualifiers.Values)
            {
                t.Enabled = false;
            }
            Array.Clear(signalLevel, 0, signalLevel.Length);
            UpdateAll();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= FirstDirection)
            {
                // SPI modules: 0 SPIA drives clock, data and select (master), 1 SPIA drives SOMI (slave), 2 and 3 the same for SPIB
                var spi = (number - FirstDirection) < 2 ? "SPIA_" : "SPIB_";
                foreach(var line in (number & 1) != 0 ? new[] { "SOMI" } : new[] { "CLK", "SIMO", "STE" })
                {
                    SetSignalDirection(spi + line, value);
                }
                return;
            }
            if(number >= FirstSignal)
            {
                if(number < FirstSignal + Signals.Length)
                {
                    signalLevel[number - FirstSignal] = value;
                    var name = Signals[number - FirstSignal];
                    foreach(var pin in Pins)
                    {
                        if(FunctionOf(pin) == name)
                        {
                            Update(pin);
                        }
                    }
                }
                return;
            }
            if(number < 0 || !Exists(number))
            {
                this.Log(LogLevel.Warning, "there is no pin {0}", number);
                return;
            }
            external[number] = value;
            sysctrl?.PinForWake(number, value);
            Qualify(number, value);
        }

        protected override ushort Read(int word)
        {
            if(word < 0x200)
            {
                return ctrl[word >> 6][word & 0x3F];
            }
            if(word < 0x300)
            {
                return 0;
            }
            var port = (word - 0x300) >> 3;
            switch(word & 7)
            {
            case 0: return (ushort)Levels(port);
            case 1: return (ushort)(Levels(port) >> 16);
            default: return 0;          // SET, CLEAR and TOGGLE read 0
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(word < 0x200)
            {
                if(Eallow)
                {
                    var r = ctrl[word >> 6];
                    var reg = word & 0x3F;
                    if((reg == 0x3C || reg == 0x3D) && (r[reg + 2] & ~value) != 0)
                    {
                        value |= r[reg + 2];        // committed lock bits stay
                    }
                    if(reg == 0x3E || reg == 0x3F)
                    {
                        value |= r[reg];
                    }
                    if(reg < 0x3C)
                    {
                        value = Locked(r, reg, r[reg], value);
                    }
                    r[reg] = value;
                    UpdatePort(word >> 6);
                }
                return;
            }
            if(word < 0x300)
            {
                return;
            }
            var port = (word - 0x300) >> 3;
            var shift = 16 * (word & 1);
            uint bits = (uint)value << shift, mask = 0xFFFFu << shift;
            switch((word & 7) >> 1)
            {
            case 0: latch[port] = (latch[port] & ~mask) | bits; break;
            case 1: latch[port] |= bits; break;
            case 2: latch[port] &= ~bits; break;
            case 3: latch[port] ^= bits; break;
            }
            UpdatePort(port);
        }

        private static string[] MakeSignals()
        {
            return MuxTable.Values.SelectMany(v => v.Split(' ')).Select(x => x.Split(':')[1]).Distinct()
                .OrderBy(x => x, StringComparer.Ordinal).ToArray();
        }

        private static bool IsInput(string signal)
        {
            return signal.EndsWith("_RX") || signal.StartsWith("EQEP") || signal.StartsWith("SD1_") || signal.StartsWith("FSIRX")
                || signal.StartsWith("PMBUSA_") || signal.StartsWith("I2CA_") || signal == "TDI" || IsSpi(signal);
        }

        private static bool IsSpi(string signal) => signal.StartsWith("SPI");

        /// <summary>GPyLOCK: the configuration of locked pins does not change.</summary>
        private static ushort Locked(ushort[] r, int reg, ushort old, ushort value)
        {
            var locks = r[0x3C] | ((uint)r[0x3D] << 16);
            if(locks == 0 || reg < 2)
            {
                return value;
            }
            uint keep = 0;
            var twoBits = reg < 0xA || (reg >= 0x20 && reg < 0x24);
            for(var b = 0; b < 16; b++)
            {
                int pin;
                if(twoBits)
                {
                    pin = 8 * ((reg < 0x20 ? reg - 2 : reg) & 3) + b / 2;
                }
                else
                {
                    pin = 16 * (reg & 1) + b;
                }
                if(Bit(locks, pin))
                {
                    keep |= 1u << b;
                }
            }
            return (ushort)((value & ~keep) | (old & keep));
        }

        private void SetFields(int pin, int gmux, int function)
        {
            var r = ctrl[pin / 32];
            var word = (pin % 32) / 8;
            var shift = 2 * (pin % 8);
            r[Mux1 + word] = (ushort)((r[Mux1 + word] & ~(3 << shift)) | (function << shift));
            r[Gmux1 + word] = (ushort)((r[Gmux1 + word] & ~(3 << shift)) | (gmux << shift));
        }

        private int Field(int pin, int reg)
        {
            return (ctrl[pin / 32][reg + (pin % 32) / 8] >> (2 * (pin % 8))) & 3;
        }

        private bool Flag(int pin, int reg)
        {
            return Bit(ctrl[pin / 32][reg + (pin % 32) / 16], pin % 16);
        }

        private string FunctionOf(int pin)
        {
            if(pin >= 64)
            {
                return null;
            }
            var f = Field(pin, Mux1);
            return f == 0 || !mux.TryGetValue(pin, out var names) ? null : names[4 * Field(pin, Gmux1) + f];
        }

        private void Qualify(int pin, bool value)
        {
            var q = Field(pin, Qsel1);
            if(q == 0 || q == 3)
            {
                if(qualifiers.TryGetValue(pin, out var old))
                {
                    old.Enabled = false;
                }
                qualified[pin] = value;
                Update(pin);
                return;
            }
            var prd = (ctrl[pin / 32][(pin % 32) / 16] >> (8 * ((pin % 16) / 8))) & 0xFF;
            var seconds = (q == 1 ? 2 : 5) * (prd == 0 ? 1.0 : 2.0 * prd) / Math.Max(1, SysClk);
            // a timer, not a scheduled action: changes that come soon one after the other must not get lost
            if(!qualifiers.TryGetValue(pin, out var t))
            {
                t = qualifiers[pin] = new LimitTimer(machine.ClockSource, 1000000000, this, "qualify" + pin, limit: 1,
                    direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true);
                t.LimitReached += () =>
                {
                    qualified[pin] = sampled[pin];
                    Update(pin);
                };
            }
            t.Enabled = false;
            sampled[pin] = value;
            t.Limit = (ulong)Math.Max(1, Math.Round(seconds * 1e9));
            t.Value = 0;
            t.Enabled = true;
        }

        private void UpdateAll()
        {
            foreach(var pin in AllPins)
            {
                Update(pin);
            }
        }

        private void UpdatePort(int port)
        {
            foreach(var pin in AllPins)
            {
                if(pin / 32 == port)
                {
                    Update(pin);
                }
            }
        }

        private void Update(int pin)
        {
            var func = FunctionOf(pin);
            bool? drive = null;
            if(pin < 64)
            {
                if(func == null)
                {
                    if(Flag(pin, Dir))
                    {
                        drive = Bit(latch[pin / 32], pin % 32);
                    }
                }
                else if(!IsInput(func) || driven.Contains(func))
                {
                    drive = signalLevel[signalIndex[func]];
                }
                if(drive == true && Flag(pin, Odr))
                {
                    drive = null;
                }
            }
            var level = drive ?? qualified[pin] ?? !Flag(pin, Pud);
            if(pin >= 224 && Flag(pin, Amsel))
            {
                level = false;      // analog mode: the digital input buffer is off
            }
            if(Connections[pin].IsSet != level)
            {
                Connections[pin].Set(level);
            }
            var inside = level ^ Flag(pin, Inv);
            if(func != null && IsInput(func))
            {
                var signal = Connections[FirstSignal + signalIndex[func]];
                if(signal.IsSet != inside)
                {
                    signal.Set(inside);
                }
            }
            if(inside != input[pin])
            {
                input[pin] = inside;
                PinChanged?.Invoke(pin, inside);
            }
        }

        private uint Levels(int port)
        {
            uint v = 0;
            for(var b = 0; b < 32; b++)
            {
                if(input[32 * port + b])
                {
                    v |= 1u << b;
                }
            }
            return v;
        }

        private static bool Exists(int pin) => pin < 60 || (pin >= 224 && pin < 248);

        private static readonly int[] Pins = Enumerable.Range(0, 60).ToArray();
        private static readonly int[] AllPins = Pins.Concat(Enumerable.Range(224, 24)).ToArray();

        private readonly ushort[][] ctrl = Enumerable.Range(0, 8).Select(_ => new ushort[0x40]).ToArray();
        private readonly uint[] latch = new uint[8];
        private readonly bool?[] external = new bool?[256], qualified = new bool?[256];
        private readonly bool[] input = new bool[256];
        private readonly bool[] sampled = new bool[256];
        private readonly Dictionary<int, LimitTimer> qualifiers = new Dictionary<int, LimitTimer>();
        private readonly Dictionary<int, string[]> mux = new Dictionary<int, string[]>();
        private readonly Dictionary<string, int> signalIndex = new Dictionary<string, int>();
        private readonly bool[] signalLevel = new bool[Signals.Length];
        private readonly HashSet<string> driven = new HashSet<string>();
        private readonly C2000_F28004x_SysCtrl sysctrl;

        private const int Qsel1 = 0x02, Mux1 = 0x06, Dir = 0x0A, Pud = 0x0C, Inv = 0x10, Odr = 0x12, Amsel = 0x14, Gmux1 = 0x20;

        private static Dictionary<int, string> MuxTable => Table.Entries;

        /// <summary>Functions of each pin: 4 x GMUX + MUX and the signal name (TI's pin map). In a class of its own because
        /// <see cref="Signals"/> is computed from it.</summary>
        private static class Table
        {
            public static readonly Dictionary<int, string> Entries = new Dictionary<int, string>
        {
            { 0, "1:EPWM1_A 6:I2CA_SDA" },
            { 1, "1:EPWM1_B 6:I2CA_SCL" },
            { 2, "1:EPWM2_A 5:OUTPUTXBAR1 6:PMBUSA_SDA 9:SCIA_TX 10:FSIRXA_D1" },
            { 3, "1:EPWM2_B 2:OUTPUTXBAR2 6:PMBUSA_SCL 7:SPIA_CLK 9:SCIA_RX 10:FSIRXA_D0" },
            { 4, "1:EPWM3_A 5:OUTPUTXBAR3 6:CANA_TX 10:FSIRXA_CLK" },
            { 5, "1:EPWM3_B 3:OUTPUTXBAR3 6:CANA_RX 7:SPIA_STE 9:FSITXA_D1" },
            { 6, "1:EPWM4_A 2:OUTPUTXBAR4 3:SYNCOUT 5:EQEP1_A 6:CANB_TX 7:SPIB_SOMI 9:FSITXA_D0" },
            { 7, "1:EPWM4_B 3:OUTPUTXBAR5 5:EQEP1_B 6:CANB_RX 7:SPIB_SIMO 9:FSITXA_CLK" },
            { 8, "1:EPWM5_A 2:CANB_TX 3:ADCSOCAO 5:EQEP1_STROBE 6:SCIA_TX 7:SPIA_SIMO 9:I2CA_SCL 10:FSITXA_D1" },
            { 9, "1:EPWM5_B 2:SCIB_TX 3:OUTPUTXBAR6 5:EQEP1_INDEX 6:SCIA_RX 7:SPIA_CLK 10:FSITXA_D0" },
            { 10, "1:EPWM6_A 2:CANB_RX 3:ADCSOCBO 5:EQEP1_A 6:SCIB_TX 7:SPIA_SOMI 9:I2CA_SDA 10:FSITXA_CLK" },
            { 11, "1:EPWM6_B 2:SCIB_RX 3:OUTPUTXBAR7 5:EQEP1_B 7:SPIA_STE 9:FSIRXA_D1" },
            { 12, "1:EPWM7_A 2:CANB_TX 5:EQEP1_STROBE 6:SCIB_TX 7:PMBUSA_CTL 9:FSIRXA_D0" },
            { 13, "1:EPWM7_B 2:CANB_RX 5:EQEP1_INDEX 6:SCIB_RX 7:PMBUSA_ALERT 9:FSIRXA_CLK" },
            { 14, "1:EPWM8_A 2:SCIB_TX 6:OUTPUTXBAR3 7:PMBUSA_SDA 9:SPIB_CLK 10:EQEP2_A" },
            { 15, "1:EPWM8_B 2:SCIB_RX 6:OUTPUTXBAR4 7:PMBUSA_SCL 9:SPIB_STE 10:EQEP2_B" },
            { 16, "1:SPIA_SIMO 2:CANB_TX 3:OUTPUTXBAR7 5:EPWM5_A 6:SCIA_TX 7:SD1_D1 9:EQEP1_STROBE 10:PMBUSA_SCL 11:XCLKOUT" },
            { 17, "1:SPIA_SOMI 2:CANB_RX 3:OUTPUTXBAR8 5:EPWM5_B 6:SCIA_RX 7:SD1_C1 9:EQEP1_INDEX 10:PMBUSA_SDA" },
            { 18, "1:SPIA_CLK 2:SCIB_TX 3:CANA_RX 5:EPWM6_A 6:I2CA_SCL 7:SD1_D2 9:EQEP2_A 10:PMBUSA_CTL 11:XCLKOUT" },
            { 22, "1:EQEP1_STROBE 3:SCIB_TX 6:SPIB_CLK 7:SD1_D4 9:LINA_TX" },
            { 24, "1:OUTPUTXBAR1 2:EQEP2_A 5:EPWM8_A 6:SPIB_SIMO 7:SD1_D1 10:PMBUSA_SCL 11:SCIA_TX 13:ERRORSTS" },
            { 25, "1:OUTPUTXBAR2 2:EQEP2_B 6:SPIB_SOMI 7:SD1_C1 9:FSITXA_D1 10:PMBUSA_SDA 11:SCIA_RX" },
            { 26, "1:OUTPUTXBAR3 2:EQEP2_INDEX 6:SPIB_CLK 7:SD1_D2 9:FSITXA_D0 10:PMBUSA_CTL 11:I2CA_SDA" },
            { 27, "1:OUTPUTXBAR4 2:EQEP2_STROBE 6:SPIB_STE 7:SD1_C2 9:FSITXA_CLK 10:PMBUSA_ALERT 11:I2CA_SCL" },
            { 28, "1:SCIA_RX 3:EPWM7_A 5:OUTPUTXBAR5 6:EQEP1_A 7:SD1_D3 9:EQEP2_STROBE 10:LINA_TX 11:SPIB_CLK 13:ERRORSTS" },
            { 29, "1:SCIA_TX 3:EPWM7_B 5:OUTPUTXBAR6 6:EQEP1_B 7:SD1_C3 9:EQEP2_INDEX 10:LINA_RX 11:SPIB_STE 13:ERRORSTS" },
            { 30, "1:CANA_RX 3:SPIB_SIMO 5:OUTPUTXBAR7 6:EQEP1_STROBE 7:SD1_D4" },
            { 31, "1:CANA_TX 3:SPIB_SOMI 5:OUTPUTXBAR8 6:EQEP1_INDEX 7:SD1_C4 9:FSIRXA_D1" },
            { 32, "1:I2CA_SDA 3:SPIB_CLK 5:EPWM8_B 6:LINA_TX 7:SD1_D3 9:FSIRXA_D0 10:CANA_TX" },
            { 33, "1:I2CA_SCL 3:SPIB_STE 5:OUTPUTXBAR4 6:LINA_RX 7:SD1_C3 9:FSIRXA_CLK 10:CANA_RX" },
            { 34, "1:OUTPUTXBAR1 6:PMBUSA_SDA" },
            { 35, "1:SCIA_RX 3:I2CA_SDA 5:CANA_RX 6:PMBUSA_SCL 7:LINA_RX 9:EQEP1_A 10:PMBUSA_CTL 15:TDI" },
            { 37, "1:OUTPUTXBAR2 3:I2CA_SCL 5:SCIA_TX 6:CANA_TX 7:LINA_TX 9:EQEP1_B 10:PMBUSA_ALERT 15:TDO" },
            { 39, "6:CANB_RX 7:FSIRXA_CLK" },
            { 40, "6:PMBUSA_SDA 7:FSIRXA_D0 9:SCIB_TX 10:EQEP1_A" },
            { 56, "1:SPIA_CLK 5:EQEP2_STROBE 6:SCIB_TX 7:SD1_D3 9:SPIB_SIMO 11:EQEP1_A" },
            { 57, "1:SPIA_STE 5:EQEP2_INDEX 6:SCIB_RX 7:SD1_C3 9:SPIB_SOMI 11:EQEP1_B" },
            { 58, "5:OUTPUTXBAR1 6:SPIB_CLK 7:SD1_D4 9:LINA_TX 10:CANB_TX 11:EQEP1_STROBE" },
            { 59, "5:OUTPUTXBAR2 6:SPIB_STE 7:SD1_C4 9:LINA_RX 10:CANB_RX 11:EQEP1_INDEX" },
        };
        }
    }
}
