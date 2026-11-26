//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.TIC2000;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// C28 GPIO of the F28M35x (SPRUH22 4.2): group 1 at word 0x5F80 (ports A GPIO0-31, B 32-63, C 64-71:
    /// CTRL, QSEL, MUX1/2, DIR; DAT/SET/CLEAR/TOGGLE at +0x40; GPTRIP1-12SEL and GPIOLPMSEL at +0x60) and
    /// group 2 at word 0x6F80 (<see cref="Concerto_C28GPIO2"/>: port E GPIO128-135 with GPEPUD, AIOMUX/AIODIR
    /// and AIODAT). Pins are those of <see cref="Concerto_Pins"/>: the C28 drives a pin only while it owns
    /// it (the M3 GPIOCSEL bit). A pin muxed to GPIO (00) follows GPxDAT when GPxDIR is set; muxed to a
    /// peripheral output it follows that signal (datasheet C28 GPIO mux table).
    ///
    /// Connections: inputs 128+s are peripheral output signals s (<see cref="Signals"/>), inputs 256+s the output
    /// enable of bidirectional signal s (eCAP APWMEN), outputs 128+s are
    /// peripheral input signals forwarded from the selected pin (mux, or GPTRIPnSEL for TZ1-3, the eCAP
    /// inputs and XINT1-3); inputs 0-63 of AIO pins (64 + n) carry external AIO levels.
    /// Input qualification is not modelled (inputs are synchronous). Control registers need EALLOW.
    /// </summary>
    public class Concerto_C28GPIO : C2000_Peripheral, IGPIOReceiver, INumberedGPIOOutput, IC2000_PinSource
    {
        public static readonly string[] Signals =
        {
            "EPWM1A", "EPWM1B", "EPWM2A", "EPWM2B", "EPWM3A", "EPWM3B", "EPWM4A", "EPWM4B", "EPWM5A", "EPWM5B",
            "EPWM6A", "EPWM6B", "EPWM7A", "EPWM7B", "EPWM8A", "EPWM8B", "EPWM9A", "EPWM9B",
            "ECAP1", "ECAP2", "ECAP3", "ECAP4", "ECAP5", "ECAP6",
            "EQEP1A", "EQEP1B", "EQEP1S", "EQEP1I", "EQEP2A", "EQEP2B", "EQEP2S", "EQEP2I", "EQEP3A", "EQEP3B", "EQEP3S", "EQEP3I",
            "SPISIMOA", "SPISOMIA", "SPICLKA", "SPISTEA", "SCIRXDA", "SCITXDA", "SDAA", "SCLA",
            "MDXA", "MDRA", "MCLKXA", "MFSXA", "MCLKRA", "MFSRA", "EPWMSYNCO", "ADCSOCAO", "ADCSOCBO", "XCLKOUT",
            "COMP1OUT", "COMP2OUT", "COMP3OUT", "COMP4OUT", "COMP5OUT", "COMP6OUT",
            "TZ1", "TZ2", "TZ3", "ECAP1IN", "ECAP2IN", "ECAP3IN", "ECAP4IN", "ECAP5IN", "ECAP6IN",
            // GPTRIP4-12SEL pin levels as ePWM digital-compare trip inputs TRIPIN4-12
            "TRIPIN4", "TRIPIN5", "TRIPIN6", "TRIPIN7", "TRIPIN8", "TRIPIN9", "TRIPIN10", "TRIPIN11", "TRIPIN12"
        };

        // peripheral functions 1-3 of GPIO0-63 (C28 GPIO mux, SPRUH22 table 4-x)
        private static readonly string[][] MuxA =
        {
            new[] { "EPWM1A", null, null }, new[] { "EPWM1B", "ECAP6", null }, new[] { "EPWM2A", null, null }, new[] { "EPWM2B", "ECAP5", null },
            new[] { "EPWM3A", null, null }, new[] { "EPWM3B", "MFSRA", "ECAP1" }, new[] { "EPWM4A", null, "EPWMSYNCO" }, new[] { "EPWM4B", "MCLKRA", "ECAP2" },
            new[] { "EPWM5A", null, "ADCSOCAO" }, new[] { "EPWM5B", null, "ECAP3" }, new[] { "EPWM6A", null, "ADCSOCBO" }, new[] { "EPWM6B", null, "ECAP4" },
            new[] { "EPWM7A", null, null }, new[] { "EPWM7B", null, null }, new[] { "EPWM8A", null, null }, new[] { "EPWM8B", null, null },
            new[] { "SPISIMOA", null, null }, new[] { "SPISOMIA", null, null }, new[] { "SPICLKA", null, null }, new[] { "SPISTEA", null, null },
            new[] { "EQEP1A", "MDXA", null }, new[] { "EQEP1B", "MDRA", null }, new[] { "EQEP1S", "MCLKXA", null }, new[] { "EQEP1I", "MFSXA", null },
            new[] { "ECAP1", "EQEP2A", null }, new[] { "ECAP2", "EQEP2B", null }, new[] { "ECAP3", "EQEP2I", null }, new[] { "ECAP4", "EQEP2S", null },
            new[] { "SCIRXDA", null, null }, new[] { "SCITXDA", null, null }, new[] { null, null, "EPWM9A" }, new[] { null, null, "EPWM9B" },
            new[] { "SDAA", "SCIRXDA", "ADCSOCAO" }, new[] { "SCLA", "EPWMSYNCO", "ADCSOCBO" }, new[] { "ECAP1", "SCIRXDA", "XCLKOUT" }, new[] { "SCITXDA", null, null },
            new[] { "SCIRXDA", null, null }, new[] { "ECAP2", null, null }, new string[3], new string[3],
            new string[3], new string[3], new string[3], new string[3], new string[3], new string[3], new string[3], new string[3],
            new[] { "ECAP5", null, null }, new[] { "ECAP6", null, null }, new[] { "EQEP1A", null, null }, new[] { "EQEP1B", null, null },
            new[] { "EQEP1S", null, null }, new[] { "EQEP1I", null, null }, new[] { "SPISIMOA", null, "EQEP3A" }, new[] { "SPISOMIA", null, "EQEP3B" },
            new[] { "SPICLKA", null, "EQEP3S" }, new[] { "SPISTEA", null, "EQEP3I" }, new[] { "MCLKRA", null, "EPWM7A" }, new[] { "MFSRA", null, "EPWM7B" },
            new[] { null, null, "EPWM8A" }, new[] { null, null, "EPWM8B" }, new[] { null, null, "EPWM9A" }, new[] { null, null, "EPWM9B" },
        };

        private static readonly string[][] MuxE =
        {
            new string[3], new[] { null, null, "COMP1OUT" }, new[] { null, null, "COMP6OUT" }, new[] { null, null, "COMP2OUT" },
            new[] { null, null, "COMP3OUT" }, new[] { null, null, "COMP4OUT" }, new string[3], new[] { null, null, "COMP5OUT" },
        };

        private static readonly HashSet<string> Outputs = new HashSet<string>
        {
            "EPWM1A", "EPWM1B", "EPWM2A", "EPWM2B", "EPWM3A", "EPWM3B", "EPWM4A", "EPWM4B", "EPWM5A", "EPWM5B", "EPWM6A", "EPWM6B",
            "EPWM7A", "EPWM7B", "EPWM8A", "EPWM8B", "EPWM9A", "EPWM9B", "SCITXDA", "MDXA", "EPWMSYNCO", "ADCSOCAO", "ADCSOCBO",
            "XCLKOUT", "COMP1OUT", "COMP2OUT", "COMP3OUT", "COMP4OUT", "COMP5OUT", "COMP6OUT",
            // bidirectional, driven while the peripheral drives them
            "ECAP1", "ECAP2", "ECAP3", "ECAP4", "ECAP5", "ECAP6", "SPISIMOA", "SPISOMIA", "SPICLKA", "SPISTEA",
            "MCLKXA", "MFSXA", "MCLKRA", "MFSRA", "SDAA", "SCLA", "EQEP1S", "EQEP1I", "EQEP2S", "EQEP2I", "EQEP3S", "EQEP3I"
        };

        public Concerto_C28GPIO(IMachine machine, Concerto_Pins pins) : base(machine, 0x80)
        {
            this.pins = pins;
            var d = new Dictionary<int, IGPIO>();
            for(var s = 0; s < Signals.Length; s++)
            {
                d[128 + s] = new GPIO();
                signalIndex[Signals[s]] = s;
            }
            Connections = d;
            pins.PinChanged += OnPin;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public event Action<int, bool> PinChanged;

        public int XintSource(int n) => trip[3 + n];

        public override void Reset()
        {
            Array.Clear(mux, 0, mux.Length);
            Array.Clear(dir, 0, dir.Length);
            Array.Clear(dat, 0, dat.Length);
            Array.Clear(ctrl, 0, ctrl.Length);
            Array.Clear(qsel, 0, qsel.Length);
            Array.Clear(trip, 0, trip.Length);
            gpepud = 0;
            aioMux = 0;
            aioDir = 0;
            aioDat = 0;
            lpmSel = 0;
            for(var b = 0; b < 8; b++)
            {
                pins.SetPull(128 + b, 1);   // GPEPUD = 0: pull-ups on
            }
            UpdateAll();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 256 && number < 256 + Signals.Length)
            {
                SetSignalDirection(Signals[number - 256], value);   // output enable of a bidirectional signal
                return;
            }
            if(number >= 128 && number < 128 + Signals.Length)
            {
                signal[number - 128] = value;
                var name = Signals[number - 128];
                for(var p = 0; p < Concerto_Pins.Count; p++)
                {
                    if(Function(p) == name)
                    {
                        Drive(p);
                    }
                }
            }
        }

        /// <summary>GPIO number of port-bit (port 0 A, 1 B, 2 C, 3 E).</summary>
        internal static int PinOf(int port, int bit) => port < 2 ? 32 * port + bit : port == 2 ? 64 + bit : 128 + bit;

        protected override ushort Read(int word)
        {
            if(word < 0x30)
            {
                var port = word >> 4;
                var r = word & 0xF;
                switch(r)
                {
                case 0x0: case 0x1: return Half(ctrl[port], r);
                case 0x2: case 0x3: case 0x4: case 0x5: return Half64(qsel, port, r - 2);
                case 0x6: case 0x7: case 0x8: case 0x9: return Half64(mux, port, r - 6);
                case 0xA: case 0xB: return Half(dir[port], r - 0xA);
                }
                return 0;
            }
            if(word >= 0x40 && word < 0x60)
            {
                var port = (word - 0x40) >> 3;
                var r = (word - 0x40) & 7;
                // GPxSET/CLEAR/TOGGLE read 0 (SPRUH22 4.2), so the compiler's read-modify-write bit-field
                // stores (OR @GPxCLEAR, #bit) only act on the written bit
                return r < 2 ? Half(Levels(port), r & 1) : (ushort)0;
            }
            if(word >= 0x60 && word < 0x68)
            {
                return trip[word - 0x60];
            }
            if(word >= 0x70 && word < 0x74)
            {
                return trip[8 + word - 0x70];
            }
            switch(word)
            {
            case 0x68: return (ushort)lpmSel;
            case 0x69: return (ushort)(lpmSel >> 16);
            case 0x6A: return (ushort)(lpmSel >> 32);
            case 0x6B: return (ushort)(lpmSel >> 48);
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(word >= 0x40 && word < 0x60)
            {
                var port = (word - 0x40) >> 3;
                var r = (word - 0x40) & 7;
                var shift = 16 * (r & 1);
                var v = (uint)value << shift;
                switch(r >> 1)
                {
                case 0: dat[port] = (dat[port] & ~(0xFFFFu << shift)) | v; break;
                case 1: dat[port] |= v; break;
                case 2: dat[port] &= ~v; break;
                case 3: dat[port] ^= v; break;
                }
                UpdatePort(port);
                return;
            }
            if(!Eallow)
            {
                return;
            }
            if(word < 0x30)
            {
                var port = word >> 4;
                var r = word & 0xF;
                switch(r)
                {
                case 0x0: case 0x1: ctrl[port] = SetHalf(ctrl[port], r, value); break;
                case 0x2: case 0x3: case 0x4: case 0x5: SetHalf64(qsel, port, r - 2, value); break;
                case 0x6: case 0x7: case 0x8: case 0x9: SetHalf64(mux, port, r - 6, value); UpdatePort(port); break;
                case 0xA: case 0xB: dir[port] = SetHalf(dir[port], r - 0xA, value); UpdatePort(port); break;
                }
                return;
            }
            if(word >= 0x60 && word < 0x68)
            {
                trip[word - 0x60] = (ushort)(value & 0x7F);
                ForwardTrips();
                return;
            }
            if(word >= 0x70 && word < 0x74)
            {
                trip[8 + word - 0x70] = (ushort)(value & 0x7F);
                ForwardTrips();
                return;
            }
            switch(word)
            {
            case 0x68: lpmSel = (lpmSel & ~0xFFFFUL) | value; break;
            case 0x69: lpmSel = (lpmSel & ~0xFFFF0000UL) | ((ulong)value << 16); break;
            case 0x6A: lpmSel = (lpmSel & ~0xFFFF00000000UL) | ((ulong)value << 32); break;
            case 0x6B: lpmSel = (lpmSel & ~0xFFFF000000000000UL) | ((ulong)value << 48); break;
            }
        }

        // ---- group 2 (port E, AIO) ----
        internal ushort Read2(int word)
        {
            switch(word)
            {
            case 0x00: case 0x01: return Half(ctrl[3], word);
            case 0x02: case 0x03: return Half64(qsel, 3, word - 2);
            case 0x06: case 0x07: return Half64(mux, 3, word - 6);
            case 0x0A: case 0x0B: return Half(dir[3], word - 0xA);
            case 0x0C: case 0x0D: return Half(gpepud, word - 0xC);
            case 0x36: case 0x37: return Half(aioMux, word - 0x36);
            case 0x3A: case 0x3B: return Half(aioDir, word - 0x3A);
            }
            if(word >= 0x40 && word < 0x48)
            {
                return Half(Levels(3), word & 1);
            }
            if(word >= 0x58 && word < 0x60)
            {
                return Half(AioLevels(), word & 1);
            }
            return 0;
        }

        internal void Write2(int word, ushort value)
        {
            if(word >= 0x40 && word < 0x48)
            {
                Write(0x58 + (word - 0x40), value);   // port E data at word 0x58.. of the merged map
                return;
            }
            if(word >= 0x58 && word < 0x60)
            {
                var shift = 16 * (word & 1);
                var v = (uint)value << shift;
                switch((word - 0x58) >> 1)
                {
                case 0: aioDat = (aioDat & ~(0xFFFFu << shift)) | v; break;
                case 1: aioDat |= v; break;
                case 2: aioDat &= ~v; break;
                case 3: aioDat ^= v; break;
                }
                return;
            }
            if(!Eallow)
            {
                return;
            }
            switch(word)
            {
            case 0x00: case 0x01: ctrl[3] = SetHalf(ctrl[3], word, value); break;
            case 0x02: case 0x03: SetHalf64(qsel, 3, word - 2, value); break;
            case 0x06: case 0x07: SetHalf64(mux, 3, word - 6, value); UpdatePort(3); break;
            case 0x0A: case 0x0B: dir[3] = SetHalf(dir[3], word - 0xA, value); UpdatePort(3); break;
            case 0x0C: case 0x0D:
                gpepud = SetHalf(gpepud, word - 0xC, value);
                for(var b = 0; b < 8; b++)
                {
                    pins.SetPull(128 + b, (gpepud & (1u << b)) == 0 ? 1 : 0);
                }
                break;
            case 0x36: case 0x37: aioMux = SetHalf(aioMux, word - 0x36, value); break;
            case 0x3A: case 0x3B: aioDir = SetHalf(aioDir, word - 0x3A, value); break;
            }
        }

        /// <summary>Is AIO<paramref name="n"/> an analog input (AIOMUX = 1x)?</summary>
        public bool AioIsAnalog(int n) => ((aioMux >> (2 * n + 1)) & 1) != 0;

        private uint AioLevels()
        {
            // AIO pins have no external model here: outputs read back
            return aioDat & aioDir;
        }

        private string Function(int pin)
        {
            int port, bit;
            if(!Locate(pin, out port, out bit))
            {
                return null;
            }
            var sel = (int)((mux[port] >> (2 * bit)) & 3);
            if(sel == 0)
            {
                return null;
            }
            var table = port == 3 ? MuxE : port == 2 ? null : MuxA;
            if(table == null)
            {
                return null;
            }
            var index = port == 3 ? bit : 32 * port + bit;
            return index < table.Length ? table[index][sel - 1] : null;
        }

        private static bool Locate(int pin, out int port, out int bit)
        {
            if(pin < 64)
            {
                port = pin >> 5;
                bit = pin & 31;
                return true;
            }
            if(pin < 72)
            {
                port = 2;
                bit = pin - 64;
                return true;
            }
            if(pin >= 128 && pin < 136)
            {
                port = 3;
                bit = pin - 128;
                return true;
            }
            port = bit = 0;
            return false;
        }

        private uint Levels(int port)
        {
            uint v = 0;
            var n = port < 2 ? 32 : 8;
            for(var b = 0; b < n; b++)
            {
                if(pins.PinLevel(PinOf(port, b)))
                {
                    v |= 1u << b;
                }
            }
            return v;
        }

        private void UpdatePort(int port)
        {
            var n = port < 2 ? 32 : 8;
            for(var b = 0; b < n; b++)
            {
                Drive(PinOf(port, b));
            }
        }

        private void UpdateAll()
        {
            for(var p = 0; p < 4; p++)
            {
                UpdatePort(p);
            }
        }

        private void Drive(int pin)
        {
            if(!Locate(pin, out var port, out var bit))
            {
                return;
            }
            var f = Function(pin);
            bool? d = null;
            if(f == null)
            {
                if((mux[port] >> (2 * bit) & 3) == 0 && (dir[port] & (1u << bit)) != 0)
                {
                    d = (dat[port] & (1u << bit)) != 0;
                }
            }
            else if(Outputs.Contains(f) && signalIndex.TryGetValue(f, out var s) && signalDriven[s])
            {
                d = signal[s];
            }
            else if(Outputs.Contains(f) && signalIndex.TryGetValue(f, out s) && !InputCapable(f))
            {
                d = signal[s];
            }
            pins.DriveC28(pin, d);
        }

        private static bool InputCapable(string f)
        {
            return f.StartsWith("ECAP") || f.StartsWith("SPI") || f.StartsWith("MCLK") || f.StartsWith("MFS")
                || f == "SDAA" || f == "SCLA" || f.EndsWith("S") && f.StartsWith("EQEP") || f.EndsWith("I") && f.StartsWith("EQEP");
        }

        /// <summary>A bidirectional peripheral signal drives its pin (true) or listens (false).</summary>
        public void SetSignalDirection(string name, bool output)
        {
            if(signalIndex.TryGetValue(name, out var s))
            {
                signalDriven[s] = output;
                for(var p = 0; p < Concerto_Pins.Count; p++)
                {
                    if(Function(p) == name)
                    {
                        Drive(p);
                    }
                }
            }
        }

        private void OnPin(int pin, bool level)
        {
            PinChanged?.Invoke(pin, level);
            var f = Function(pin);
            if(f != null && signalIndex.TryGetValue(f, out var s) && !(Outputs.Contains(f) && !InputCapable(f)))
            {
                Connections[128 + s].Set(level);
            }
            ForwardTrip(pin, level);
        }

        private void ForwardTrips()
        {
            for(var i = 0; i < trip.Length; i++)
            {
                var pin = trip[i];
                if(pin < 64)
                {
                    ForwardTrip(pin, pins.PinLevel(pin));
                }
            }
        }

        private void ForwardTrip(int pin, bool level)
        {
            // GPTRIP1-3 = TZ1-3, 4-6 = XINT1-3 (through PinChanged), 7-12 = eCAP1-6 inputs
            for(var i = 0; i < trip.Length; i++)
            {
                if(trip[i] != pin)
                {
                    continue;
                }
                string name = i < 3 ? "TZ" + (i + 1) : i >= 6 ? "ECAP" + (i - 5) + "IN" : null;
                if(name != null && signalIndex.TryGetValue(name, out var s))
                {
                    Connections[128 + s].Set(level);
                }
                if(i >= 3 && signalIndex.TryGetValue("TRIPIN" + (i + 1), out var t))
                {
                    Connections[128 + t].Set(level);
                }
            }
        }

        private static ushort Half(uint v, int part) => (ushort)(v >> (16 * part));
        private static uint SetHalf(uint v, int part, ushort value) => (v & ~(0xFFFFu << (16 * part))) | ((uint)value << (16 * part));
        private static ushort Half64(ulong[] a, int port, int part) => (ushort)(a[port] >> (16 * part));
        private static void SetHalf64(ulong[] a, int port, int part, ushort value)
        {
            a[port] = (a[port] & ~(0xFFFFUL << (16 * part))) | ((ulong)value << (16 * part));
        }

        private readonly Concerto_Pins pins;
        private readonly ulong[] mux = new ulong[4], qsel = new ulong[4];
        private readonly uint[] dir = new uint[4], dat = new uint[4], ctrl = new uint[4];
        private readonly ushort[] trip = new ushort[12];
        private readonly bool[] signal = new bool[80], signalDriven = new bool[80];
        private readonly Dictionary<string, int> signalIndex = new Dictionary<string, int>();
        private uint gpepud, aioMux, aioDir, aioDat;
        private ulong lpmSel;
    }

    /// <summary>Group 2 of <see cref="Concerto_C28GPIO"/> at word 0x6F80 (port E, AIO).</summary>
    public class Concerto_C28GPIO2 : C2000_Peripheral
    {
        public Concerto_C28GPIO2(IMachine machine, Concerto_C28GPIO gpio) : base(machine, 0x80)
        {
            this.gpio = gpio;
        }

        public override void Reset()
        {
        }

        protected override ushort Read(int word) => gpio.Read2(word);
        protected override void Write(int word, ushort value) => gpio.Write2(word, value);

        private readonly Concerto_C28GPIO gpio;
    }
}
