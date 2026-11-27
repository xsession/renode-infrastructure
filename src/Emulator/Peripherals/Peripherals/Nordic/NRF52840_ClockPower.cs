//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Miscellaneous;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// nRF52840 CLOCK + POWER (both live in the 0x40000000 page and share interrupt 0). The CLOCK registers are
    /// served by Renode's <see cref="NRF_CLOCK"/>; this class adds POWER: RESETREAS (write 1 to clear; SREQ after
    /// a reset requested by the CPU, or the reason given to <see cref="SetNextResetReason"/> /
    /// <see cref="WakeFromSystemOff"/>), GPREGRET/GPREGRET2 (kept across resets other than power-on),
    /// SYSTEMOFF (halts the CPU), POFCON with a POFWARN event driven by <see cref="SupplyVoltage"/>,
    /// DCDCEN/DCDCEN0, RAM[n].POWER/POWERSET/POWERCLR, RAMSTATUS, USB supply detection (USBREGSTATUS and the
    /// USBDETECTED/USBREMOVED/USBPWRRDY events, driven by <see cref="VbusPresent"/>), MAINREGSTATUS,
    /// the SLEEPENTER/SLEEPEXIT events (<see cref="Sleep"/>) and the CONSTLAT/LOWPWR tasks.
    /// </summary>
    public class NRF52840_ClockPower : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INRFEventProvider
    {
        public NRF52840_ClockPower(IMachine machine, bool highVoltageMode = false)
        {
            this.machine = machine;
            this.highVoltageMode = highVoltageMode;
            IRQ = new GPIO();
            clock = new NRF_CLOCK(machine);
            clock.IRQ.Connect(this, 0);
            Reset();
        }

        public void Reset()
        {
            clock.Reset();
            for(var i = 0; i < ramPower.Length; i++)
            {
                ramPower[i] = 0xFFFF;
            }
            events.Clear();
            inten = 0;
            pofcon = 0;
            dcdcen = 0;
            dcdcen0 = 0;
            constlat = false;
            systemOff = false;
            if(powerOnDone)
            {
                resetReason |= pendingReason == 0 ? SReq : pendingReason;
            }
            pendingReason = 0;
            powerOnDone = true;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            offset &= 0xFFC;
            switch(offset)
            {
            case 0x108: case 0x114: case 0x118: case 0x11C: case 0x120: case 0x124:
                return events.Contains(offset) ? 1u : 0u;
            case 0x304: case 0x308:
                return inten | (clock.ReadDoubleWord(0x304) & ~PowerIntMask);
            case 0x400:
                return resetReason;
            case 0x428:
                return 0xF;
            case 0x438:
                return (vbus ? 1u : 0u) | (vbus && usbReady ? 2u : 0u);
            case 0x510:
                return pofcon;
            case 0x51C:
                return gpregret;
            case 0x520:
                return gpregret2;
            case 0x578:
                return dcdcen;
            case 0x580:
                return dcdcen0;
            case 0x640:
                return highVoltageMode ? 1u : 0u;
            }
            if(offset >= 0x900 && offset < 0x900 + 0x10 * ramPower.Length)
            {
                return (offset & 0xF) <= 0x8 ? ramPower[(offset - 0x900) / 0x10] : 0u;
            }
            return clock.ReadDoubleWord(offset);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            offset &= 0xFFC;
            switch(offset)
            {
            case 0x78:
                if((value & 1) != 0) { constlat = true; }
                return;
            case 0x7C:
                if((value & 1) != 0) { constlat = false; }
                return;
            case 0x108: case 0x114: case 0x118: case 0x11C: case 0x120: case 0x124:
                if((value & 1) == 0)
                {
                    events.Remove(offset);
                }
                else
                {
                    events.Add(offset);
                }
                if(offset >= 0x11C)
                {
                    clock.WriteDoubleWord(offset, value);
                }
                Update();
                return;
            case 0x304:
                inten |= value & PowerIntMask;
                clock.WriteDoubleWord(offset, value & ~PowerIntMask);
                Update();
                return;
            case 0x308:
                inten &= ~(value & PowerIntMask);
                clock.WriteDoubleWord(offset, value & ~PowerIntMask);
                Update();
                return;
            case 0x400:
                resetReason &= ~value;
                return;
            case 0x500:
                if((value & 1) != 0)
                {
                    EnterSystemOff();
                }
                return;
            case 0x510:
                pofcon = value & 0x1F1F;
                CheckPof();
                return;
            case 0x51C:
                gpregret = value & 0xFF;
                return;
            case 0x520:
                gpregret2 = value & 0xFF;
                return;
            case 0x578:
                dcdcen = value & 1;
                return;
            case 0x580:
                dcdcen0 = value & 1;
                return;
            }
            if(offset >= 0x900 && offset < 0x900 + 0x10 * ramPower.Length)
            {
                var n = (int)((offset - 0x900) / 0x10);
                switch(offset & 0xF)
                {
                case 0x0: ramPower[n] = value & 0x30003; break;
                case 0x4: ramPower[n] |= value & 0x30003; break;
                case 0x8: ramPower[n] &= ~(value & 0x30003); break;
                }
                return;
            }
            clock.WriteDoubleWord(offset, value);
        }

        public void OnGPIO(int number, bool value)
        {
            clockIrq = value;
            Update();
        }

        /// <summary>Supply voltage seen by the power-fail comparator (V).</summary>
        public double SupplyVoltage
        {
            get => supply;
            set
            {
                supply = value;
                CheckPof();
            }
        }

        /// <summary>USB VBUS present: raises USBDETECTED (and USBPWRRDY if the USB regulator is already on); clearing it
        /// raises USBREMOVED.</summary>
        public bool VbusPresent
        {
            get => vbus;
            set
            {
                if(value == vbus)
                {
                    return;
                }
                vbus = value;
                usbReady = value && usbRegulator;
                if(value)
                {
                    Raise(0x11C);
                    if(usbReady)
                    {
                        Raise(0x124);
                    }
                }
                else
                {
                    Raise(0x120);
                }
            }
        }

        /// <summary>The USB regulator runs while USBD is enabled: with VBUS present its output becomes ready
        /// (USBREGSTATUS.OUTPUTRDY, USBPWRRDY). Called by the USBD model.</summary>
        public void SetUsbRegulator(bool on)
        {
            usbRegulator = on;
            if(on && vbus && !usbReady)
            {
                usbReady = true;
                Raise(0x124);
            }
            else if(!on)
            {
                usbReady = false;
            }
        }

        /// <summary>True after SYSTEMOFF was written, until the next reset.</summary>
        public bool InSystemOff => systemOff;

        /// <summary>Wake from System OFF (GPIO DETECT, LPCOMP, NFC, VBUS): resets the machine with the given
        /// RESETREAS bit (OFF = 0x10000, LPCOMP = 0x20000, DIF = 0x40000, NFC = 0x80000, VBUS = 0x100000).</summary>
        public void WakeFromSystemOff(uint reason = 0x10000)
        {
            pendingReason = reason;
            machine.RequestReset();
        }

        /// <summary>RESETREAS bit for the next reset (RESETPIN = 1, DOG = 2, SREQ = 4, LOCKUP = 8).</summary>
        public void SetNextResetReason(uint reason)
        {
            pendingReason = reason;
        }

        /// <summary>The core enters (true) or leaves (false) sleep: raises SLEEPENTER / SLEEPEXIT.</summary>
        public void Sleep(bool entering)
        {
            Raise(entering ? 0x114 : 0x118);
        }

        public bool ConstantLatency => constlat;

        public long Size => 0x1000;

        public GPIO IRQ { get; }

        public event Action<uint> EventTriggered;

        private void EnterSystemOff()
        {
            systemOff = true;
            this.Log(LogLevel.Info, "System OFF");
            foreach(var cpu in machine.SystemBus.GetCPUs())
            {
                cpu.IsHalted = true;
            }
        }

        private void CheckPof()
        {
            if((pofcon & 1) == 0)
            {
                return;
            }
            var thr = 1.7 + 0.1 * ((pofcon >> 1) & 0xF);
            if(supply < thr)
            {
                Raise(0x108);
            }
        }

        private void Raise(long offset)
        {
            events.Add(offset);
            if(offset >= 0x11C)
            {
                clock.WriteDoubleWord(offset, 1);
            }
            EventTriggered?.Invoke((uint)offset);
            Update();
        }

        private void Update()
        {
            var power = false;
            foreach(var e in events)
            {
                if((inten & (1u << (int)((e - 0x100) / 4))) != 0)
                {
                    power = true;
                }
            }
            IRQ.Set(clockIrq || power);
        }

        private uint resetReason;
        private uint pendingReason;
        private bool powerOnDone;
        private uint inten;
        private uint pofcon;
        private uint gpregret;
        private uint gpregret2;
        private uint dcdcen;
        private uint dcdcen0;
        private bool constlat;
        private bool systemOff;
        private bool clockIrq;
        private bool vbus;
        private bool usbReady;
        private bool usbRegulator;
        private double supply = 3.0;

        private readonly uint[] ramPower = new uint[9];
        private readonly HashSet<long> events = new HashSet<long>();
        private readonly NRF_CLOCK clock;
        private readonly IMachine machine;
        private readonly bool highVoltageMode;

        // POFWARN (bit 2), SLEEPENTER (5), SLEEPEXIT (6), USBDETECTED (7), USBREMOVED (8), USBPWRRDY (9)
        private const uint PowerIntMask = (1u << 2) | (1u << 5) | (1u << 6) | (1u << 7) | (1u << 8) | (1u << 9);
        private const uint SReq = 0x4;
    }
}
