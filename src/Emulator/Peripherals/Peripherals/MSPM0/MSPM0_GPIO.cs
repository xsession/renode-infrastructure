//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// IOMUX (0x40428000): PINCM1..n (0x4 + 4 (n - 1)): PF function (5:0), PC connect (7), PIPD
    /// (16), PIPU (17), INENA (18), HYSTEN (19), DRV (20), HIZ1 open drain (25), INV (26), WUEN (27),
    /// WCOMP (28), WAKESTAT (13). The PINCM table (pin and functions per PF value) comes from the
    /// SDK device header (<c>device</c>: "mspm0g350x", "mspm0c110x").
    ///
    /// A pin connected (PC) to GPIO (PF 1) is driven by the port's DOUT when DOE is set; to a
    /// peripheral function it follows that peripheral's output signal ("TIMA0_CCP0", ...). An
    /// open-drain (HIZ1) 1 and an undriven pin take the external level (GPIO inputs 0-31 port A,
    /// 32-63 port B, 64-95 port C) or the pull (PIPU 1, PIPD and none 0). With INENA the level
    /// (inverted by INV) reaches the GPIO DIN or the peripheral input signal. Outputs 0-95 report
    /// the pin levels. Peripherals and ports find each other by instance name.
    /// </summary>
    public class MSPM0_IOMUX : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput,
        IRegisterablePeripheral<IGPIOReceiver, NumberRegistrationPoint<int>>, IRegisterablePeripheral<IGPIOSender, NumberRegistrationPoint<int>>
    {
        // LEDs, buttons and other pin devices can be registered at a pin number
        public void Register(IGPIOReceiver peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(IGPIOReceiver peripheral)
        {
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        public void Register(IGPIOSender peripheral, NumberRegistrationPoint<int> registrationPoint)
        {
            machine.RegisterAsAChildOf(this, peripheral, registrationPoint);
        }

        public void Unregister(IGPIOSender peripheral)
        {
            machine.UnregisterAsAChildOf(this, peripheral);
        }

        public MSPM0_IOMUX(IMachine machine, string device = "mspm0g350x")
        {
            this.machine = machine;
            if(!MSPM0_PinMux.Tables.TryGetValue(device, out var table))
            {
                throw new ConstructionException("unknown device " + device);
            }
            pincmCount = table.Length - 1;
            pinOf = new int[table.Length];
            functions = new string[table.Length][];
            var gpios = new Dictionary<int, IGPIO>();
            for(var n = 1; n < table.Length; n++)
            {
                var parts = table[n].Split('|');
                pinOf[n] = PinIndex(parts[0]);
                functions[n] = parts;
                if(pinOf[n] >= 0)
                {
                    pincmOfPin[pinOf[n]] = n;
                }
            }
            for(var i = 0; i < 96; i++)
            {
                gpios[i] = new GPIO();
            }
            Connections = gpios;
            pincm = new uint[table.Length];
            context = MSPM0_Context.Of(machine);
            context.Iomux = this;
            Reset();
        }

        public long Size => 0x2000;
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void Reset()
        {
            Array.Clear(pincm, 0, pincm.Length);
            for(var i = 0; i < pincm.Length; i++)
            {
                pincm[i] = 0x00000000;
            }
            for(var n = 1; n <= pincmCount; n++)
            {
                Update(n);
            }
        }

        /// <summary>External level on pin (0-31 PA, 32-63 PB).</summary>
        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= 96)
            {
                return;
            }
            external[number] = value;
            if(pincmOfPin.TryGetValue(number, out var n))
            {
                Update(n);
            }
        }

        /// <summary>Release the external drive of a pin (it then follows its pull).</summary>
        public void Release(int pin)
        {
            external.Remove(pin);
            if(pincmOfPin.TryGetValue(pin, out var n))
            {
                Update(n);
            }
        }

        public bool PinLevel(int pin) => levels.TryGetValue(pin, out var l) && l;

        /// <summary>Record the edges of a pin (time in seconds of virtual time).</summary>
        public void RecordPin(int pin)
        {
            edges[pin] = new List<KeyValuePair<double, bool>>();
        }

        /// <summary>Recorded edges as "time:level" (seconds).</summary>
        public string PinEdges(int pin)
        {
            if(!edges.TryGetValue(pin, out var list))
            {
                return "";
            }
            return string.Join(" ", list.ConvertAll(e => string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:0.#########}:{1}", e.Key, e.Value ? 1 : 0)));
        }

        /// <summary>Frequency (Hz) from the last two rising edges recorded on the pin (0 if fewer).</summary>
        public double PinFrequency(int pin)
        {
            var r = Rising(pin);
            return r.Count < 2 ? 0 : 1.0 / (r[r.Count - 1] - r[r.Count - 2]);
        }

        /// <summary>Duty cycle (0-1) of the last complete period recorded on the pin.</summary>
        public double PinDuty(int pin)
        {
            if(!edges.TryGetValue(pin, out var list))
            {
                return 0;
            }
            var r = Rising(pin);
            if(r.Count < 2)
            {
                return 0;
            }
            var start = r[r.Count - 2];
            var end = r[r.Count - 1];
            foreach(var e in list)
            {
                if(!e.Value && e.Key > start && e.Key <= end)
                {
                    return (e.Key - start) / (end - start);
                }
            }
            return 1;
        }

        private List<double> Rising(int pin)
        {
            var r = new List<double>();
            if(edges.TryGetValue(pin, out var list))
            {
                foreach(var e in list)
                {
                    if(e.Value)
                    {
                        r.Add(e.Key);
                    }
                }
            }
            return r;
        }

        public uint ReadDoubleWord(long offset)
        {
            var n = PincmIndex(offset);
            return n > 0 ? pincm[n] : 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var n = PincmIndex(offset);
            if(n <= 0)
            {
                return;
            }
            if((value & (1u << 13)) != 0)
            {
                value &= ~(1u << 13);   // WAKESTAT: write 1 to clear (kept 0)
            }
            pincm[n] = value & 0x1E1F00BF;
            Update(n);
        }

        /// <summary>A GPIO port changed DOUT/DOE.</summary>
        internal void GpioChanged(char port, int bit)
        {
            if(pincmOfPin.TryGetValue(PortPin(port, bit), out var n))
            {
                Update(n);
            }
        }

        /// <summary>A peripheral output signal ("TIMA0_CCP0").</summary>
        public void DriveSignal(string signal, bool level)
        {
            signals[signal] = level;
            if(!users.TryGetValue(signal, out var list))
            {
                list = new List<int>();
                for(var n = 1; n <= pincmCount; n++)
                {
                    foreach(var f in functions[n])
                    {
                        if(f == signal)
                        {
                            list.Add(n);
                        }
                    }
                }
                users[signal] = list;
            }
            foreach(var n in list)
            {
                if(Function(n) == signal)
                {
                    Update(n);
                }
            }
        }

        private string Function(int n)
        {
            var pf = (int)(pincm[n] & 0x3F);
            return pf >= 1 && pf < functions[n].Length ? functions[n][pf] : "";
        }

        private void Update(int n)
        {
            var pin = pinOf[n];
            var cfg = pincm[n];
            var connected = (cfg & 0x80) != 0;
            var pf = (int)(cfg & 0x3F);
            var inv = (cfg & (1u << 26)) != 0;
            bool? drive = null;
            if(connected && pin >= 0)
            {
                if(pf == 1)
                {
                    var port = context.Gpio((char)('A' + pin / 32));
                    if(port != null && port.OutputEnabled(pin % 32))
                    {
                        drive = port.Output(pin % 32);
                    }
                }
                else if(pf > 1)
                {
                    var f = Function(n);
                    if(f != "" && signals.TryGetValue(f, out var s))
                    {
                        drive = s;
                    }
                }
            }
            if(drive.HasValue)
            {
                drive = drive.Value ^ inv;
                if(drive.Value && (cfg & (1u << 25)) != 0)
                {
                    drive = null;       // open drain releases a 1
                }
            }
            bool level;
            if(drive.HasValue)
            {
                level = drive.Value;
            }
            else if(pin >= 0 && external.TryGetValue(pin, out var e))
            {
                level = e;
            }
            else
            {
                level = (cfg & (1u << 17)) != 0;    // pull-up, otherwise low
            }
            if(pin < 0)
            {
                return;
            }
            var changed = !levels.TryGetValue(pin, out var old) || old != level;
            levels[pin] = level;
            if(changed)
            {
                Connections[pin].Set(level);
                if(edges.TryGetValue(pin, out var log))
                {
                    log.Add(new KeyValuePair<double, bool>(machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds, level));
                    if(log.Count > 100000)
                    {
                        log.RemoveRange(0, 50000);
                    }
                }
            }
            // input paths
            var input = (cfg & (1u << 18)) != 0 ? level ^ inv : false;
            context.Gpio((char)('A' + pin / 32))?.SetInput(pin % 32, input);
            if(pf > 1 && (cfg & (1u << 18)) != 0)
            {
                var f = Function(n);
                if(f != "")
                {
                    context.RouteInput(f, input);
                }
            }
        }

        private int PincmIndex(long offset)
        {
            if(offset < 4 || (offset & 3) != 0)
            {
                return -1;
            }
            var n = (int)(offset / 4);
            return n <= pincmCount ? n : -1;
        }

        private static int PinIndex(string name)
        {
            if(name.Length < 3 || name[0] != 'P')
            {
                return -1;
            }
            return PortPin(name[1], int.Parse(name.Substring(2)));
        }

        private static int PortPin(char port, int bit) => 32 * (port - 'A') + bit;

        private readonly IMachine machine;
        private readonly MSPM0_Context context;
        private readonly int pincmCount;
        private readonly int[] pinOf;
        private readonly string[][] functions;
        private readonly uint[] pincm;
        private readonly Dictionary<int, int> pincmOfPin = new Dictionary<int, int>();
        private readonly Dictionary<int, bool> external = new Dictionary<int, bool>();
        private readonly Dictionary<int, bool> levels = new Dictionary<int, bool>();
        private readonly Dictionary<int, List<KeyValuePair<double, bool>>> edges = new Dictionary<int, List<KeyValuePair<double, bool>>>();
        private readonly Dictionary<string, bool> signals = new Dictionary<string, bool>();
        private readonly Dictionary<string, List<int>> users = new Dictionary<string, List<int>>();
    }

    /// <summary>
    /// GPIO port (GPIOA 0x400A0000, GPIOB 0x400A2000): DOUT31_0 with SET/CLR/TGL, the per-byte
    /// DOUTx_y and DINx_y views (bit 8k is pin k of the group), DOE31_0 with SET/CLR, DIN31_0,
    /// POLARITY15_0/31_16 (2 bits per pin: rising, falling, both) setting CPU_INT RIS bit n and
    /// the generic events (GEN_EVENT0 at 0x1050 for pins 0-15 on FPUB_0, GEN_EVENT1 at 0x1080 for
    /// pins 16-31 on FPUB_1). SUB0CFG/SUB1CFG: an event on FSUB_0/1 sets, clears or toggles
    /// (OUTPOLICY) the pin INDEX (0-15 for SUB0, 16-31 for SUB1). CTL, FASTWAKE, FILTEREN, DMAMASK
    /// are stored (input filters are not modelled). Pins go through the IOMUX (instance name
    /// "GPIOA"/"GPIOB" selects the port letter).
    /// </summary>
    public class MSPM0_GPIO : MSPM0_Peripheral
    {
        public MSPM0_GPIO(IMachine machine, string name = "GPIOA") : base(machine, 0x2000, 0)
        {
            port = name[name.Length - 1];
            Name = name;
            Context.RegisterGpio(port, this);
            Reset();
        }

        public bool OutputEnabled(int bit) => Bit(doe, bit);
        public bool Output(int bit) => Bit(dout, bit);

        /// <summary>Pin level as seen through the IOMUX input path.</summary>
        public void SetInput(int bit, bool level)
        {
            var old = Bit(din, bit);
            din = level ? din | (1u << bit) : din & ~(1u << bit);
            if(old == level)
            {
                return;
            }
            var pol = (bit < 16 ? polarity15_0 >> (2 * bit) : polarity31_16 >> (2 * (bit - 16))) & 3;
            var hit = (level && (pol & 1) != 0) || (!level && (pol & 2) != 0);
            if(hit)
            {
                SetRaw(0, 1u << bit);
                SetRaw(bit < 16 ? 1 : 2, 1u << bit);
            }
        }

        public override void OnSubscribedEvent(int portIndex)
        {
            var cfg = portIndex == 0 ? sub0cfg : sub1cfg;
            if((cfg & 1) == 0)
            {
                return;
            }
            var bit = (int)((cfg >> 16) & 0xF) + (portIndex == 0 ? 0 : 16);
            switch((cfg >> 8) & 3)
            {
            case 0: dout |= 1u << bit; break;
            case 1: dout &= ~(1u << bit); break;
            default: dout ^= 1u << bit; break;
            }
            Changed(1u << bit);
        }

        protected override MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.Generic, MSPM0_EventKind.Generic, MSPM0_EventKind.None };
        protected override int[] GroupPublisher => new[] { 0, 1, 1 };

        protected override void ResetRegisters()
        {
            var old = dout | doe;
            dout = doe = 0;
            polarity15_0 = polarity31_16 = 0;
            ctl = fastwake = sub0cfg = sub1cfg = filteren15_0 = filteren31_16 = dmamask = 0;
            Changed(old);
        }

        protected override uint ReadRegister(long offset)
        {
            if(offset >= 0x1200 && offset < 0x1220)
            {
                return Bytes(dout, (int)(offset - 0x1200));
            }
            if(offset >= 0x1300 && offset < 0x1320)
            {
                return Bytes(din, (int)(offset - 0x1300));
            }
            switch(offset)
            {
            case 0x1280: return dout;
            case 0x12C0: return doe;
            case 0x1380: return din;
            case 0x1390: return polarity15_0;
            case 0x13A0: return polarity31_16;
            case 0x1400: return ctl;
            case 0x1404: return fastwake;
            case 0x1500: return sub0cfg;
            case 0x1508: return filteren15_0;
            case 0x150C: return filteren31_16;
            case 0x1510: return dmamask;
            case 0x1520: return sub1cfg;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            if(offset >= 0x1200 && offset < 0x1220)
            {
                var first = 4 * (int)((offset - 0x1200) / 4);
                var old = dout;
                for(var k = 0; k < 4; k++)
                {
                    var bit = first + k;
                    dout = Bit(value, 8 * k) ? dout | (1u << bit) : dout & ~(1u << bit);
                }
                Changed(old ^ dout);
                return;
            }
            var before = dout;
            var beforeOe = doe;
            switch(offset)
            {
            case 0x1280: dout = value; break;
            case 0x1290: dout |= value; break;
            case 0x12A0: dout &= ~value; break;
            case 0x12B0: dout ^= value; break;
            case 0x12C0: doe = value; break;
            case 0x12D0: doe |= value; break;
            case 0x12E0: doe &= ~value; break;
            case 0x1390: polarity15_0 = value; break;
            case 0x13A0: polarity31_16 = value; break;
            case 0x1400: ctl = value & 1; break;
            case 0x1404: fastwake = value; break;
            case 0x1500: sub0cfg = value & 0x000F0301; break;
            case 0x1508: filteren15_0 = value; break;
            case 0x150C: filteren31_16 = value; break;
            case 0x1510: dmamask = value; break;
            case 0x1520: sub1cfg = value & 0x000F0301; break;
            }
            Changed((before ^ dout) | (beforeOe ^ doe));
        }

        private static uint Bytes(uint v, int byteOffset)
        {
            var first = 4 * (byteOffset / 4);
            var r = 0u;
            for(var k = 0; k < 4; k++)
            {
                if(Bit(v, first + k))
                {
                    r |= 1u << (8 * k);
                }
            }
            return r;
        }

        private void Changed(uint bits)
        {
            if(bits == 0 || Context.Iomux == null)
            {
                return;
            }
            for(var b = 0; b < 32; b++)
            {
                if(Bit(bits, b))
                {
                    Context.Iomux.GpioChanged(port, b);
                }
            }
        }

        private readonly char port;
        private uint dout, doe, din, polarity15_0, polarity31_16, ctl, fastwake, sub0cfg, sub1cfg, filteren15_0, filteren31_16, dmamask;
    }
}
