//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// F2806x GPIO (0x6F80, 0x80 words: control, data and interrupt-select registers) with the
    /// F28069 pin multiplexer (GPIO0-58, AIO0-15).
    ///
    /// Connection numbers (both directions):
    ///   0..58   the pins: inputs drive input pins, outputs follow the pin level
    ///   64..79  AIO0..AIO15
    ///   128+s   peripheral signal s (<see cref="Signals"/>): peripheral outputs arrive as inputs
    ///           128+s; input signals are forwarded from the selected pin as outputs 128+s.
    /// A pin muxed to an output signal follows that signal; muxed to GPIO it follows GPxDAT
    /// when GPxDIR is set. Input qualification (GPxQSEL: sync, 3 or 6 samples of
    /// 2 x QUALPRD SYSCLKOUT, async) delays input changes accordingly. Pull-ups (GPxPUD = 0)
    /// make undriven inputs read 1. GPIOXINTnSEL selects the XINT pins (<see cref="PinChanged"/>).
    /// Control registers need EALLOW.
    /// </summary>
    public class C2000_GPIO : C2000_Peripheral, IGPIOReceiver, INumberedGPIOOutput, IC2000_PinSource
    {
        /// <summary>Peripheral signal names; index s is connection 128+s.</summary>
        public static readonly string[] Signals =
        {
            "EPWM1A", "EPWM1B", "EPWM2A", "EPWM2B", "EPWM3A", "EPWM3B", "EPWM4A", "EPWM4B",
            "EPWM5A", "EPWM5B", "EPWM6A", "EPWM6B", "EPWM7A", "EPWM7B", "EPWM8A", "EPWM8B",
            "COMP1OUT", "COMP2OUT", "COMP3OUT", "EPWMSYNCI", "EPWMSYNCO", "ADCSOCAO", "ADCSOCBO",
            "SPISIMOA", "SPISOMIA", "SPICLKA", "SPISTEA", "SPISIMOB", "SPISOMIB", "SPICLKB", "SPISTEB",
            "SCIRXDA", "SCITXDA", "SCIRXDB", "SCITXDB", "ECAP1", "ECAP2", "ECAP3",
            "TZ1", "TZ2", "TZ3", "EQEP1A", "EQEP1B", "EQEP1S", "EQEP1I", "EQEP2A", "EQEP2B", "EQEP2S", "EQEP2I",
            "MDXA", "MDRA", "MCLKXA", "MFSXA", "MCLKRA", "MFSRA", "SDAA", "SCLA", "CANRXA", "CANTXA",
            "HRCAP1", "HRCAP2", "HRCAP3", "HRCAP4", "XCLKOUT"
        };

        /// <summary>Signals that are peripheral inputs (forwarded from the pin).</summary>
        private static readonly HashSet<string> InputSignals = new HashSet<string>
        {
            "EPWMSYNCI", "SCIRXDA", "SCIRXDB", "TZ1", "TZ2", "TZ3", "EQEP1A", "EQEP1B", "EQEP2A", "EQEP2B",
            "MDRA", "CANRXA", "HRCAP1", "HRCAP2", "HRCAP3", "HRCAP4",
            // bidirectional: forwarded as inputs too
            "SPISIMOA", "SPISOMIA", "SPICLKA", "SPISTEA", "SPISIMOB", "SPISOMIB", "SPICLKB", "SPISTEB",
            "ECAP1", "ECAP2", "ECAP3", "EQEP1S", "EQEP1I", "EQEP2S", "EQEP2I", "MCLKXA", "MFSXA", "MCLKRA",
            "MFSRA", "SDAA", "SCLA"
        };

        /// <summary>Peripheral functions 1-3 per pin (F28069 datasheet, GPIOA/B MUX tables).</summary>
        private static readonly string[][] Mux =
        {
            new[] { "EPWM1A", null, null }, new[] { "EPWM1B", null, "COMP1OUT" }, new[] { "EPWM2A", null, null },
            new[] { "EPWM2B", "SPISOMIA", "COMP2OUT" }, new[] { "EPWM3A", null, null }, new[] { "EPWM3B", "SPISIMOA", "ECAP1" },
            new[] { "EPWM4A", "EPWMSYNCI", "EPWMSYNCO" }, new[] { "EPWM4B", "SCIRXDA", "ECAP2" }, new[] { "EPWM5A", null, "ADCSOCAO" },
            new[] { "EPWM5B", "SCITXDB", "ECAP3" }, new[] { "EPWM6A", null, "ADCSOCBO" }, new[] { "EPWM6B", "SCIRXDB", "ECAP1" },
            new[] { "TZ1", "SCITXDA", "SPISIMOB" }, new[] { "TZ2", null, "SPISOMIB" }, new[] { "TZ3", "SCITXDB", "SPICLKB" },
            new[] { "ECAP2", "SCIRXDB", "SPISTEB" },
            new[] { "SPISIMOA", null, "TZ2" }, new[] { "SPISOMIA", null, "TZ3" }, new[] { "SPICLKA", "SCITXDB", "XCLKOUT" },
            new[] { "SPISTEA", "SCIRXDB", "ECAP1" }, new[] { "EQEP1A", "MDXA", "COMP1OUT" }, new[] { "EQEP1B", "MDRA", "COMP2OUT" },
            new[] { "EQEP1S", "MCLKXA", "SCITXDB" }, new[] { "EQEP1I", "MFSXA", "SCIRXDB" }, new[] { "ECAP1", "EQEP2A", "SPISIMOB" },
            new[] { "ECAP2", "EQEP2B", "SPISOMIB" }, new[] { "ECAP3", "EQEP2I", "SPICLKB" }, new[] { "HRCAP2", "EQEP2S", "SPISTEB" },
            new[] { "SCIRXDA", "SDAA", "TZ2" }, new[] { "SCITXDA", "SCLA", "TZ3" }, new[] { "CANRXA", "EQEP2I", "EPWM7A" },
            new[] { "CANTXA", "EQEP2S", "EPWM8A" },
            new[] { "SDAA", "EPWMSYNCI", "ADCSOCAO" }, new[] { "SCLA", "EPWMSYNCO", "ADCSOCBO" }, new[] { "COMP2OUT", null, "COMP3OUT" },
            new string[3], new string[3], new string[3], new string[3], new string[3],
            new[] { "EPWM7A", "SCITXDB", null }, new[] { "EPWM7B", "SCIRXDB", null }, new[] { "EPWM8A", "TZ1", "COMP1OUT" },
            new[] { "EPWM8B", "TZ2", "COMP2OUT" }, new[] { "MFSRA", "SCIRXDB", "EPWM7B" },
            new string[3], new string[3], new string[3], new string[3], new string[3],
            new[] { "EQEP1A", "MDXA", "TZ1" }, new[] { "EQEP1B", "MDRA", "TZ2" }, new[] { "EQEP1S", "MCLKXA", "TZ3" },
            new[] { "EQEP1I", "MFSXA", null }, new[] { "SPISIMOA", "EQEP2A", "HRCAP1" }, new[] { "SPISOMIA", "EQEP2B", "HRCAP2" },
            new[] { "SPICLKA", "EQEP2I", "HRCAP3" }, new[] { "SPISTEA", "EQEP2S", "HRCAP4" }, new[] { "MCLKRA", "SCITXDB", "EPWM7A" },
        };

        public const int Pins = 59;

        public C2000_GPIO(IMachine machine) : base(machine, 0x80)
        {
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Pins; i++)
            {
                c[i] = new GPIO();
            }
            for(var i = 0; i < 16; i++)
            {
                c[64 + i] = new GPIO();
            }
            for(var s = 0; s < Signals.Length; s++)
            {
                c[128 + s] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>A pin's level changed (pin, level) — used by XINT and LPM wake-up.</summary>
        public event Action<int, bool> PinChanged;

        /// <summary>Pin selected for XINTn (0-2).</summary>
        public int XintSource(int n) => xintSel[n] & 0x1F;

        /// <summary>Pins that wake the device from STANDBY/HALT (GPIOLPMSEL).</summary>
        public uint LowPowerWakeMask => lpmSel;

        /// <summary>Current level of pin (0-58).</summary>
        public bool PinLevel(int pin) => pinLevel[pin];

        public override void Reset()
        {
            Array.Clear(mux, 0, mux.Length);
            Array.Clear(qsel, 0, qsel.Length);
            Array.Clear(ctrl, 0, ctrl.Length);
            dir[0] = dir[1] = 0;
            pud[0] = 0x00000FFF;
            pud[1] = 0;
            latch[0] = latch[1] = 0;
            aioMux = 0xFFFFFFFF;
            aioDir = 0;
            aioLatch = 0;
            Array.Clear(xintSel, 0, 3);
            lpmSel = 0;
            gpactrl2 = 0;
            for(var i = 0; i < Pins; i++)
            {
                external[i] = null;
                qualified[i] = null;
            }
            Array.Clear(aioExternal, 0, aioExternal.Length);
            Array.Clear(signalLevel, 0, signalLevel.Length);
            for(var i = 0; i < Pins; i++)
            {
                pinLevel[i] = false;
                Update(i);
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 0 && number < Pins)
            {
                external[number] = value;
                Qualify(number, value);
            }
            else if(number >= 64 && number < 80)
            {
                aioExternal[number - 64] = value;
                UpdateAio(number - 64);
            }
            else if(number >= 128 && number < 128 + Signals.Length)
            {
                signalLevel[number - 128] = value;
                var name = Signals[number - 128];
                for(var p = 0; p < Pins; p++)
                {
                    if(FunctionOf(p) == name)
                    {
                        Update(p);
                    }
                }
            }
        }

        protected override ushort Read(int word)
        {
            switch(word)
            {
            case 0x00: return (ushort)ctrl[0];
            case 0x01: return (ushort)(ctrl[0] >> 16);
            case 0x02: case 0x03: case 0x04: case 0x05: return Half(qsel, 0, word - 0x02);
            case 0x06: case 0x07: case 0x08: case 0x09: return Half(mux, 0, word - 0x06);
            case 0x0A: return (ushort)dir[0];
            case 0x0B: return (ushort)(dir[0] >> 16);
            case 0x0C: return (ushort)pud[0];
            case 0x0D: return (ushort)(pud[0] >> 16);
            case 0x0E: return gpactrl2;
            case 0x10: return (ushort)ctrl[1];
            case 0x11: return (ushort)(ctrl[1] >> 16);
            case 0x12: case 0x13: case 0x14: case 0x15: return Half(qsel, 32, word - 0x12);
            case 0x16: case 0x17: case 0x18: case 0x19: return Half(mux, 32, word - 0x16);
            case 0x1A: return (ushort)dir[1];
            case 0x1B: return (ushort)(dir[1] >> 16);
            case 0x1C: return (ushort)pud[1];
            case 0x1D: return (ushort)(pud[1] >> 16);
            case 0x36: return (ushort)aioMux;
            case 0x37: return (ushort)(aioMux >> 16);
            case 0x3A: return (ushort)aioDir;
            case 0x3B: return (ushort)(aioDir >> 16);
            // GPxDAT reads the pins; GPxSET/CLEAR/TOGGLE always read back 0 (SPRUH18 table 1-87 and on), so the
            // compiler's read-modify-write bit-field stores only act on the written bit
            case 0x40: return (ushort)PortLevels(0);
            case 0x41: return (ushort)(PortLevels(0) >> 16);
            case 0x48: return (ushort)PortLevels(1);
            case 0x49: return (ushort)(PortLevels(1) >> 16);
            case 0x58: return AioLevels();
            case 0x60: case 0x61: case 0x62: return xintSel[word - 0x60];
            case 0x68: return (ushort)lpmSel;
            case 0x69: return (ushort)(lpmSel >> 16);
            default: return 0;
            }
        }

        protected override void Write(int word, ushort value)
        {
            if(word >= 0x40 && word < 0x60)
            {
                WriteData(word, value);
                return;
            }
            if(!Eallow)
            {
                return;
            }
            switch(word)
            {
            case 0x00: ctrl[0] = (ctrl[0] & 0xFFFF0000) | value; break;
            case 0x01: ctrl[0] = (ctrl[0] & 0xFFFF) | ((uint)value << 16); break;
            case 0x02: case 0x03: case 0x04: case 0x05: SetHalf(qsel, 0, word - 0x02, value, Pins); break;
            case 0x06: case 0x07: case 0x08: case 0x09: SetHalf(mux, 0, word - 0x06, value, Pins); UpdateAll(); break;
            case 0x0A: dir[0] = (dir[0] & 0xFFFF0000) | value; UpdateAll(); break;
            case 0x0B: dir[0] = (dir[0] & 0xFFFF) | ((uint)value << 16); UpdateAll(); break;
            case 0x0C: pud[0] = (pud[0] & 0xFFFF0000) | value; UpdateAll(); break;
            case 0x0D: pud[0] = (pud[0] & 0xFFFF) | ((uint)value << 16); UpdateAll(); break;
            case 0x0E: gpactrl2 = (ushort)(value & 1); break;
            case 0x10: ctrl[1] = (ctrl[1] & 0xFFFF0000) | value; break;
            case 0x11: ctrl[1] = (ctrl[1] & 0xFFFF) | ((uint)value << 16); break;
            case 0x12: case 0x13: case 0x14: case 0x15: SetHalf(qsel, 32, word - 0x12, value, Pins); break;
            case 0x16: case 0x17: case 0x18: case 0x19: SetHalf(mux, 32, word - 0x16, value, Pins); UpdateAll(); break;
            case 0x1A: dir[1] = (dir[1] & 0xFFFF0000) | value; UpdateAll(); break;
            case 0x1B: dir[1] = (dir[1] & 0xFFFF) | ((uint)value << 16); UpdateAll(); break;
            case 0x1C: pud[1] = (pud[1] & 0xFFFF0000) | value; UpdateAll(); break;
            case 0x1D: pud[1] = (pud[1] & 0xFFFF) | ((uint)value << 16); UpdateAll(); break;
            case 0x36: aioMux = (aioMux & 0xFFFF0000) | value; UpdateAioAll(); break;
            case 0x37: aioMux = (aioMux & 0xFFFF) | ((uint)value << 16); UpdateAioAll(); break;
            case 0x3A: aioDir = (aioDir & 0xFFFF0000) | value; UpdateAioAll(); break;
            case 0x3B: aioDir = (aioDir & 0xFFFF) | ((uint)value << 16); UpdateAioAll(); break;
            case 0x60: case 0x61: case 0x62: xintSel[word - 0x60] = (ushort)(value & 0x1F); break;
            case 0x68: lpmSel = (lpmSel & 0xFFFF0000) | value; break;
            case 0x69: lpmSel = (lpmSel & 0xFFFF) | ((uint)value << 16); break;
            }
        }

        /// <summary>Is analog input AIOn configured as ADC input (AIOMUX1 = 1x)?</summary>
        public bool AioIsAnalog(int n) => ((aioMux >> (2 * n + 1)) & 1) != 0;

        private void WriteData(int word, ushort value)
        {
            int port, half;
            if(word >= 0x50 && word < 0x58)
            {
                return;     // reserved
            }
            if(word < 0x58)
            {
                port = (word - 0x40) / 8;
                half = word & 1;
                var reg = (word & 7) >> 1;      // 0 DAT, 1 SET, 2 CLEAR, 3 TOGGLE
                uint bits = (uint)value << (16 * half), mask = 0xFFFFu << (16 * half);
                switch(reg)
                {
                case 0: latch[port] = (latch[port] & ~mask) | bits; break;
                case 1: latch[port] |= bits; break;
                case 2: latch[port] &= ~bits; break;
                case 3: latch[port] ^= bits; break;
                }
                for(var b = 0; b < 32; b++)
                {
                    var pin = 32 * port + b;
                    if(pin < Pins && ((mask >> b) & 1) != 0)
                    {
                        Update(pin);
                    }
                }
            }
            else
            {
                half = word & 1;
                var reg = (word - 0x58) >> 1;
                uint bits = (uint)value << (16 * half), mask = 0xFFFFu << (16 * half);
                switch(reg)
                {
                case 0: aioLatch = (aioLatch & ~mask) | bits; break;
                case 1: aioLatch |= bits; break;
                case 2: aioLatch &= ~bits; break;
                case 3: aioLatch ^= bits; break;
                }
                UpdateAioAll();
            }
        }

        private string FunctionOf(int pin)
        {
            var m = mux[pin];
            return m == 0 || pin >= Mux.Length ? null : Mux[pin][m - 1];
        }

        private void UpdateAll()
        {
            for(var p = 0; p < Pins; p++)
            {
                Update(p);
            }
        }

        private void Qualify(int pin, bool value)
        {
            var q = qsel[pin];
            if(q == 0 || q == 3)
            {
                qualified[pin] = value;
                Update(pin);
                return;
            }
            var samples = q == 1 ? 3 : 6;
            var prd = (ctrl[pin / 32] >> (8 * ((pin % 32) / 8))) & 0xFF;
            var period = prd == 0 ? 1.0 : 2.0 * prd;
            var seconds = (samples - 1) * period / Math.Max(1, SysClk);
            var seq = ++qualSeq[pin];
            machine.ScheduleAction(TimeInterval.FromSeconds(seconds), _ =>
            {
                if(qualSeq[pin] == seq)
                {
                    qualified[pin] = value;
                    Update(pin);
                }
            });
        }

        private void Update(int pin)
        {
            var port = pin / 32;
            var bit = pin % 32;
            var func = FunctionOf(pin);
            bool? drive = null;
            if(func == null)
            {
                if(Bit(dir[port], bit))
                {
                    drive = Bit(latch[port], bit);
                }
            }
            else if(!InputSignals.Contains(func) || IsBidirectionalDriven(func))
            {
                var s = Array.IndexOf(Signals, func);
                if(s >= 0)
                {
                    drive = signalLevel[s];
                }
            }
            bool level;
            if(drive.HasValue)
            {
                level = drive.Value;
            }
            else
            {
                level = qualified[pin] ?? (Bit(pud[port], bit) ? false : true);
            }
            var changed = level != pinLevel[pin];
            pinLevel[pin] = level;
            if(Connections[pin].IsSet != level)
            {
                Connections[pin].Set(level);
            }
            if(func != null && InputSignals.Contains(func))
            {
                var s = Array.IndexOf(Signals, func);
                if(s >= 0 && Connections[128 + s].IsSet != level)
                {
                    Connections[128 + s].Set(level);
                }
            }
            if(changed)
            {
                PinChanged?.Invoke(pin, level);
            }
        }

        private bool IsBidirectionalDriven(string func)
        {
            // bidirectional signals that the peripheral drives as outputs (master SPI clock/MOSI, APWM, I2C...)
            var s = Array.IndexOf(Signals, func);
            return s >= 0 && signalDriven.Contains(func);
        }

        /// <summary>Declare a bidirectional signal as driven by its peripheral (e.g. SPI master SIMO/CLK).</summary>
        public void SetSignalDirection(string signal, bool output)
        {
            if(output)
            {
                signalDriven.Add(signal);
            }
            else
            {
                signalDriven.Remove(signal);
            }
            UpdateAll();
        }

        private void UpdateAio(int n)
        {
            var level = !AioIsAnalog(n) && Bit(aioDir, n) ? Bit(aioLatch, n) : aioExternal[n];
            if(Connections[64 + n].IsSet != level)
            {
                Connections[64 + n].Set(level);
            }
        }

        private void UpdateAioAll()
        {
            for(var n = 0; n < 16; n++)
            {
                UpdateAio(n);
            }
        }

        private uint PortLevels(int port)
        {
            uint v = 0;
            for(var b = 0; b < 32; b++)
            {
                var pin = 32 * port + b;
                if(pin < Pins && pinLevel[pin])
                {
                    v |= 1u << b;
                }
            }
            return v;
        }

        private ushort AioLevels()
        {
            ushort v = 0;
            for(var n = 0; n < 16; n++)
            {
                if(!AioIsAnalog(n) && (Bit(aioDir, n) ? Bit(aioLatch, n) : aioExternal[n]))
                {
                    v |= (ushort)(1 << n);
                }
            }
            return v;
        }

        private static ushort Half(byte[] fields, int firstPin, int index)
        {
            // 2 bits per pin, 8 pins per 16-bit half
            ushort v = 0;
            for(var i = 0; i < 8; i++)
            {
                var pin = firstPin + 8 * index + i;
                if(pin < fields.Length)
                {
                    v |= (ushort)((fields[pin] & 3) << (2 * i));
                }
            }
            return v;
        }

        private static void SetHalf(byte[] fields, int firstPin, int index, ushort value, int pins)
        {
            for(var i = 0; i < 8; i++)
            {
                var pin = firstPin + 8 * index + i;
                if(pin < pins)
                {
                    fields[pin] = (byte)((value >> (2 * i)) & 3);
                }
            }
        }

        private readonly byte[] mux = new byte[64], qsel = new byte[64];
        private readonly uint[] ctrl = new uint[2], dir = new uint[2], pud = new uint[2], latch = new uint[2];
        private uint aioMux, aioDir, aioLatch, lpmSel;
        private ushort gpactrl2;
        private readonly ushort[] xintSel = new ushort[3];
        private readonly bool?[] external = new bool?[Pins], qualified = new bool?[Pins];
        private readonly bool[] aioExternal = new bool[16];
        private readonly bool[] pinLevel = new bool[Pins];
        private readonly bool[] signalLevel = new bool[Signals.Length];
        private readonly int[] qualSeq = new int[Pins];
        private readonly HashSet<string> signalDriven = new HashSet<string>();
    }
}
