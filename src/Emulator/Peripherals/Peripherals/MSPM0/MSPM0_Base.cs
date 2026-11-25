//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>Clocks of an MSPM0 device (provided by SYSCTL).</summary>
    public interface IMSPM0_Clocks
    {
        /// <summary>Main clock: CPU and PD1 bus clock.</summary>
        ulong MCLK { get; }
        /// <summary>Ultra-low-power clock: PD0 bus clock.</summary>
        ulong ULPCLK { get; }
        /// <summary>Middle-frequency clock (4 MHz from SYSOSC).</summary>
        ulong MFCLK { get; }
        /// <summary>Middle-frequency precision clock (4 MHz).</summary>
        ulong MFPCLK { get; }
        ulong LFCLK { get; }
        ulong HFCLK { get; }
        /// <summary>SYSOSC frequency.</summary>
        ulong SYSOSC { get; }
        /// <summary>SYSPLL outputs (0 when off).</summary>
        ulong SYSPLLCLK0 { get; }
        ulong SYSPLLCLK1 { get; }
        ulong SYSPLLCLK2X { get; }
        event Action ClocksChanged;
    }

    /// <summary>How an event-management group (after CPU_INT) leaves the peripheral.</summary>
    public enum MSPM0_EventKind
    {
        /// <summary>Fixed DMA route: output EVENTn pulses, the DMA acknowledge clears RIS.</summary>
        Dma,
        /// <summary>Generic route: published on the channel in FPUB_x, acknowledged (RIS cleared).</summary>
        Generic,
        /// <summary>Not present.</summary>
        None
    }

    /// <summary>
    /// Per-machine bookkeeping: the MSPM0 peripherals (generic event subscribers) and the clocks.
    /// The event fabric has no registers; publishing on channel c delivers the event to every
    /// subscriber port (FSUB_x) holding c (the 1:1 and splitter restrictions are not enforced).
    /// </summary>
    public sealed class MSPM0_Context
    {
        public static MSPM0_Context Of(IMachine machine)
        {
            return contexts.GetValue(machine, m => new MSPM0_Context());
        }

        public IMSPM0_Clocks Clocks { get; set; }
        public MSPM0_IOMUX Iomux { get; set; }

        public void RegisterGpio(char port, MSPM0_GPIO gpio)
        {
            gpios[port] = gpio;
        }

        public MSPM0_GPIO Gpio(char port) => gpios.TryGetValue(port, out var g) ? g : null;

        public void RegisterName(string name, MSPM0_Peripheral p)
        {
            named[name] = p;
        }

        /// <summary>A pin level reaching peripheral input signal "INSTANCE_FUNCTION".</summary>
        public void RouteInput(string signal, bool level)
        {
            foreach(var kv in named)
            {
                if(signal.StartsWith(kv.Key + "_", StringComparison.Ordinal))
                {
                    kv.Value.OnSignalInput(signal.Substring(kv.Key.Length + 1), level);
                }
            }
            SignalInput?.Invoke(signal, level);
        }

        /// <summary>Analog node voltages (internal outputs such as "DAC0", "OPA0", "VREF", "GPAMP").</summary>
        public double Node(string name, double fallback = 0) => nodes.TryGetValue(name, out var v) ? v : fallback;

        public void SetNode(string name, double volts)
        {
            nodes[name] = volts;
            AnalogChanged?.Invoke();
        }

        public event Action AnalogChanged;

        /// <summary>Supply voltage VDD (VDDA) in volts.</summary>
        public double Vdd { get; set; } = 3.3;

        /// <summary>Die temperature in degrees Celsius (temperature sensor channels).</summary>
        public double Temperature { get; set; } = 25.0;

        /// <summary>A DMA channel completed a transfer started by trigger number t.</summary>
        public void RaiseDmaDone(int trigger)
        {
            foreach(var p in peripherals.ToArray())
            {
                if(p.DmaTriggerRx == trigger)
                {
                    p.OnDmaDone(true);
                }
                if(p.DmaTriggerTx == trigger)
                {
                    p.OnDmaDone(false);
                }
            }
        }

        /// <summary>A DMA channel was enabled: peripherals re-assert DMA triggers whose condition holds.</summary>
        public void RetriggerDma()
        {
            foreach(var p in peripherals.ToArray())
            {
                p.RetriggerDma();
            }
        }

        /// <summary>Timer cross trigger output TRIG0 of instance (name).</summary>
        public event Action<string> CrossTrigger;

        public void RaiseCrossTrigger(string source)
        {
            CrossTrigger?.Invoke(source);
        }

        /// <summary>Inputs of shared signals (e.g. TIMA_FAULT0) for subscribers that are not named instances.</summary>
        public event Action<string, bool> SignalInput;

        public void Register(MSPM0_Peripheral p)
        {
            if(!peripherals.Contains(p))
            {
                peripherals.Add(p);
            }
        }

        public void Publish(int channel, MSPM0_Peripheral source)
        {
            if(channel <= 0 || channel > 15)
            {
                return;
            }
            foreach(var p in peripherals.ToArray())
            {
                for(var port = 0; port < 2; port++)
                {
                    if(p.SubscribedChannel(port) == channel)
                    {
                        p.OnSubscribedEvent(port);
                    }
                }
            }
        }

        private readonly List<MSPM0_Peripheral> peripherals = new List<MSPM0_Peripheral>();
        private readonly Dictionary<char, MSPM0_GPIO> gpios = new Dictionary<char, MSPM0_GPIO>();
        private readonly Dictionary<string, double> nodes = new Dictionary<string, double>();
        private readonly Dictionary<string, MSPM0_Peripheral> named = new Dictionary<string, MSPM0_Peripheral>();
        private static readonly ConditionalWeakTable<IMachine, MSPM0_Context> contexts = new ConditionalWeakTable<IMachine, MSPM0_Context>();
    }

    /// <summary>
    /// Common part of the MSPM0 peripherals (SLAU846 chapters 7 and the peripheral register maps):
    ///  * GPRCM: PWREN (0x800, key 0x26), RSTCTL (0x804, key 0xB1: RESETASSERT resets the
    ///    peripheral and sets STAT.RESETSTKY, RESETSTKYCLR), CLKCFG (0x808), STAT (0x814).
    ///  * Event subscriber ports FSUB_0/1 (0x400/0x404) and publisher ports FPUB_0/1 (0x444/0x448),
    ///    channel 0 (none) to 15.
    ///  * Event management groups at 0x1020 (CPU_INT), 0x1050, 0x1080, 0x10B0: IIDX, IMASK, RIS,
    ///    MIS, ISET, ICLR. CPU_INT drives output IRQ (level, MIS != 0); reading its IIDX returns the
    ///    lowest pending MIS bit + 1 and clears it. The other groups are DMA triggers (output
    ///    EVENTn pulses) or generic events (published on FPUB) per <see cref="GroupKinds"/>; the
    ///    handshake acknowledge clears the bit. EVT_MODE (0x10E0) and DESC (0x10FC).
    /// Other offsets are the peripheral's (<see cref="ReadRegister"/>). The peripheral's bus
    /// clock is MCLK (power domain 1) or ULPCLK (power domain 0).
    /// </summary>
    public abstract class MSPM0_Peripheral : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize
    {
        // 8/16-bit accesses: an aligned access is a 32-bit access with the value zero extended
        // (data registers such as TXDATA take it as is); unaligned ones read-modify-write.
        public byte ReadByte(long offset) => (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        public ushort ReadWord(long offset) => (ushort)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 2)));

        public virtual void WriteByte(long offset, byte value)
        {
            if((offset & 3) == 0)
            {
                WriteDoubleWord(offset, value);
                return;
            }
            var shift = (int)(8 * (offset & 3));
            var old = ReadDoubleWord(offset & ~3L);
            WriteDoubleWord(offset & ~3L, (old & ~(0xFFu << shift)) | ((uint)value << shift));
        }

        public virtual void WriteWord(long offset, ushort value)
        {
            if((offset & 3) == 0)
            {
                WriteDoubleWord(offset, value);
                return;
            }
            var old = ReadDoubleWord(offset & ~3L);
            WriteDoubleWord(offset & ~3L, (old & 0xFFFF) | ((uint)value << 16));
        }

        protected MSPM0_Peripheral(IMachine machine, long size = 0x2000, int powerDomain = 1)
        {
            this.machine = machine;
            Size = size;
            PowerDomain = powerDomain;
            IRQ = new GPIO();
            EVENT1 = new GPIO();
            EVENT2 = new GPIO();
            EVENT3 = new GPIO();
            eventOutputs = new[] { IRQ, EVENT1, EVENT2, EVENT3 };
            Context = MSPM0_Context.Of(machine);
            Context.Register(this);
        }

        public long Size { get; }
        public int PowerDomain { get; set; }

        /// <summary>Instance name ("TIMA0", "UART0") used for pin signals ("TIMA0_CCP0").</summary>
        public string Name
        {
            get => name;
            set
            {
                name = value;
                Context.RegisterName(value, this);
            }
        }

        /// <summary>DMA trigger numbers of the RX (EVENT1) and TX (EVENT2) publishers, for DMA_DONE.</summary>
        public int DmaTriggerRx { get; set; } = -1;
        public int DmaTriggerTx { get; set; } = -1;

        /// <summary>Re-assert DMA trigger conditions that hold (DMA triggers are levels in hardware).</summary>
        public virtual void RetriggerDma()
        {
        }

        /// <summary>The DMA finished a transfer triggered by this peripheral.</summary>
        public virtual void OnDmaDone(bool rx)
        {
        }

        /// <summary>A pin level reached input function (e.g. "CCP0") of this instance.</summary>
        public virtual void OnSignalInput(string function, bool level)
        {
        }
        public GPIO IRQ { get; }
        public GPIO EVENT1 { get; }
        public GPIO EVENT2 { get; }
        public GPIO EVENT3 { get; }

        public virtual void Reset()
        {
            pwren = 0;
            resetSticky = false;
            clkcfg = 0;
            fsub[0] = fsub[1] = 0;
            fpub[0] = fpub[1] = 0;
            for(var g = 0; g < 4; g++)
            {
                ris[g] = imask[g] = 0;
            }
            IRQ.Unset();
            ResetRegisters();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x400: return fsub[0];
            case 0x404: return fsub[1];
            case 0x444: return fpub[0];
            case 0x448: return fpub[1];
            case 0x800: return pwren;
            case 0x808: return clkcfg;
            case 0x814: return resetSticky ? 0x10000u : 0;
            case 0x10E0: return EventMode;
            case 0x10FC: return Description;
            }
            if(offset >= 0x1020 && offset < 0x10E0 && HasGroup((int)((offset - 0x1020) / 0x30)))
            {
                var g = (int)((offset - 0x1020) / 0x30);
                switch((offset - 0x1020) % 0x30)
                {
                case 0x00: return ReadIidx(g);
                case 0x08: return imask[g];
                case 0x10: return ris[g];
                case 0x18: return ris[g] & imask[g];
                default: return 0;
                }
            }
            return ReadRegister(offset);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x400: fsub[0] = value & 0xF; return;
            case 0x404: fsub[1] = value & 0xF; return;
            case 0x444: fpub[0] = value & 0xF; return;
            case 0x448: fpub[1] = value & 0xF; return;
            case 0x800:
                if((value >> 24) == 0x26)
                {
                    var was = Powered;
                    pwren = value & 1;
                    if(was != Powered)
                    {
                        OnPowerChanged();
                    }
                }
                return;
            case 0x804:
                if((value >> 24) == 0xB1)
                {
                    if((value & 2) != 0)
                    {
                        resetSticky = false;
                    }
                    if((value & 1) != 0)
                    {
                        var p = pwren;
                        Reset();
                        pwren = p;
                        resetSticky = true;
                    }
                }
                return;
            case 0x808:
                if((value >> 24) == 0xA9)
                {
                    clkcfg = value & 0x00FFFFFF;
                }
                return;
            }
            if(offset >= 0x1020 && offset < 0x10E0 && HasGroup((int)((offset - 0x1020) / 0x30)))
            {
                var g = (int)((offset - 0x1020) / 0x30);
                switch((offset - 0x1020) % 0x30)
                {
                case 0x08: imask[g] = value; UpdateGroup(g); return;
                case 0x20: SetRaw(g, value); return;
                case 0x28: ClearRaw(g, value); return;
                default: return;
                }
            }
            WriteRegister(offset, value);
        }

        /// <summary>Channel subscribed on port 0/1 (0: none).</summary>
        public int SubscribedChannel(int port) => (int)fsub[port];

        /// <summary>An event arrived on subscriber port 0 or 1.</summary>
        public virtual void OnSubscribedEvent(int port)
        {
        }

        protected abstract uint ReadRegister(long offset);
        protected abstract void WriteRegister(long offset, uint value);
        protected abstract void ResetRegisters();

        protected virtual void OnPowerChanged()
        {
        }

        /// <summary>Kinds of the groups at 0x1050, 0x1080, 0x10B0, and the FPUB port of generic ones.</summary>
        protected virtual MSPM0_EventKind[] GroupKinds => new[] { MSPM0_EventKind.None, MSPM0_EventKind.None, MSPM0_EventKind.None };
        /// <summary>False for a group whose registers the peripheral handles itself (SYSCTL NMI at 0x1050).</summary>
        protected virtual bool HasGroup(int g) => true;
        protected virtual int[] GroupPublisher => new[] { 0, 1, 1 };
        protected virtual uint EventMode => 0;
        protected virtual uint Description => 0;

        protected bool Powered => (pwren & 1) != 0;

        protected IMSPM0_Clocks Clocks => Context.Clocks;
        protected ulong BusClock => Clocks == null ? DefaultClock : (PowerDomain == 0 ? Clocks.ULPCLK : Clocks.MCLK);
        protected virtual ulong DefaultClock => 32000000;

        /// <summary>Set raw interrupt/event bits of group g (0 CPU_INT, 1-3).</summary>
        protected void SetRaw(int g, uint bits)
        {
            var before = ris[g] & imask[g];
            ris[g] |= bits;
            var risen = (ris[g] & imask[g]) & ~before;
            if(g == 0)
            {
                UpdateGroup(0);
            }
            else if(risen != 0)
            {
                Deliver(g, risen);
            }
        }

        protected void ClearRaw(int g, uint bits)
        {
            ris[g] &= ~bits;
            if(g == 0)
            {
                UpdateGroup(0);
            }
        }

        protected uint Raw(int g) => ris[g];
        protected uint Mask(int g) => imask[g];

        /// <summary>Publish directly on FPUB port p (for publishers without a GEN_EVENT group).</summary>
        protected void PublishPort(int p)
        {
            Context.Publish((int)fpub[p], this);
        }

        /// <summary>Drive output function (e.g. "CCP0") of this instance to the pins selecting it.</summary>
        protected void DriveSignal(string function, bool level)
        {
            if(name != null)
            {
                Context.Iomux?.DriveSignal(name + "_" + function, level);
            }
        }

        protected void Log(string format, params object[] args)
        {
            this.Log(LogLevel.Debug, format, args);
        }

        protected static bool Bit(uint value, int bit) => (value & (1u << bit)) != 0;

        protected readonly IMachine machine;
        protected readonly MSPM0_Context Context;

        private uint ReadIidx(int g)
        {
            var mis = ris[g] & imask[g];
            if(mis == 0)
            {
                return 0;
            }
            var bit = 0;
            while((mis & (1u << bit)) == 0)
            {
                bit++;
            }
            ClearRaw(g, 1u << bit);
            OnIidxRead(g, bit);
            return (uint)bit + 1;
        }

        /// <summary>Hook: an interrupt was acknowledged through IIDX (some sources re-assert).</summary>
        protected virtual void OnIidxRead(int g, int bit)
        {
        }

        private void UpdateGroup(int g)
        {
            if(g == 0)
            {
                IRQ.Set((ris[0] & imask[0]) != 0);
                return;
            }
            var mis = ris[g] & imask[g];
            if(mis != 0)
            {
                Deliver(g, mis);
            }
        }

        private void Deliver(int g, uint bits)
        {
            var kinds = GroupKinds;
            var kind = g - 1 < kinds.Length ? kinds[g - 1] : MSPM0_EventKind.None;
            // the four-way handshake acknowledges at once: clear before delivering so the
            // receiver can raise the next event
            ris[g] &= ~bits;
            if(kind == MSPM0_EventKind.None)
            {
                return;
            }
            if(delivering[g])
            {
                pendingDelivery[g] = true;
                return;
            }
            delivering[g] = true;
            try
            {
                do
                {
                    pendingDelivery[g] = false;
                    if(kind == MSPM0_EventKind.Dma)
                    {
                        eventOutputs[g].Blink();
                    }
                    else
                    {
                        eventOutputs[g].Blink();
                        Context.Publish((int)fpub[GroupPublisher[g - 1]], this);
                    }
                }
                while(pendingDelivery[g]);
            }
            finally
            {
                delivering[g] = false;
            }
        }

        private string name;
        private uint pwren, clkcfg;
        private bool resetSticky;
        private readonly uint[] fsub = new uint[2], fpub = new uint[2];
        private readonly uint[] ris = new uint[4], imask = new uint[4];
        private readonly bool[] delivering = new bool[4], pendingDelivery = new bool[4];
        private readonly GPIO[] eventOutputs;
    }

    /// <summary>
    /// CPUSS (0x40400000): interrupt groups INT_GROUP0-4 (0x1100 + 0x30 g: IIDX, IMASK all ones,
    /// RIS, MIS, ISET, ICLR) and CTL (prefetch/cache, storage only). GPIO input 8 g + n is source n
    /// of group g (level); outputs GROUP0-4 go to the NVIC. A source sets its RIS bit while high;
    /// IIDX returns the lowest pending source + 1 and clears it (it sets again while the source
    /// stays high).
    /// </summary>
    public class MSPM0_CPUSS : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver
    {
        public MSPM0_CPUSS(IMachine machine)
        {
            GROUP0 = new GPIO();
            GROUP1 = new GPIO();
            GROUP2 = new GPIO();
            GROUP3 = new GPIO();
            GROUP4 = new GPIO();
            outputs = new[] { GROUP0, GROUP1, GROUP2, GROUP3, GROUP4 };
            Reset();
        }

        public GPIO GROUP0 { get; }
        public GPIO GROUP1 { get; }
        public GPIO GROUP2 { get; }
        public GPIO GROUP3 { get; }
        public GPIO GROUP4 { get; }
        public long Size => 0x2000;

        public void Reset()
        {
            for(var g = 0; g < 5; g++)
            {
                ris[g] = level[g] = 0;
                outputs[g].Unset();
            }
            ctl = 0x7;
        }

        public void OnGPIO(int number, bool value)
        {
            var g = number / 8;
            var b = number % 8;
            if(g >= 5)
            {
                return;
            }
            if(value)
            {
                level[g] |= 1u << b;
                ris[g] |= 1u << b;
            }
            else
            {
                level[g] &= ~(1u << b);
            }
            Update(g);
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset == 0x1300)
            {
                return ctl;
            }
            if(offset == 0x10FC)
            {
                return 0;
            }
            if(offset >= 0x1100 && offset < 0x1100 + 5 * 0x30)
            {
                var g = (int)((offset - 0x1100) / 0x30);
                switch((offset - 0x1100) % 0x30)
                {
                case 0x00:
                    if(ris[g] == 0)
                    {
                        return 0;
                    }
                    var bit = 0;
                    while((ris[g] & (1u << bit)) == 0)
                    {
                        bit++;
                    }
                    ris[g] &= ~(1u << bit);
                    ris[g] |= level[g] & (1u << bit);
                    Update(g);
                    return (uint)bit + 1;
                case 0x08: return 0xFF;
                case 0x10:
                case 0x18: return ris[g];
                }
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x1300)
            {
                ctl = value & 7;
                return;
            }
            if(offset >= 0x1100 && offset < 0x1100 + 5 * 0x30)
            {
                var g = (int)((offset - 0x1100) / 0x30);
                switch((offset - 0x1100) % 0x30)
                {
                case 0x20: ris[g] |= value & 0xFF; break;
                case 0x28: ris[g] &= ~value | level[g]; break;
                }
                Update(g);
            }
        }

        private void Update(int g)
        {
            outputs[g].Set((ris[g] | level[g]) != 0);
        }

        private readonly uint[] ris = new uint[5], level = new uint[5];
        private readonly GPIO[] outputs;
        private uint ctl;
    }
}
