//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// NVMCTRL of the SAM D09/D10/D11 (DS40001707 chapter 22).
    /// <list type="bullet">
    /// <item>Commands (CTRLA.CMD with CMDEX 0xA5): ER erases the row (four pages) at ADDR (in 16-bit words), EAR
    /// the auxiliary (user) row, WP / WAP / PBC / LR / UR / SPRM / CPRM / SSB / INVALL are accepted. Writes to the
    /// flash reach it directly (the page buffer is not modelled), so WP has nothing left to do.</item>
    /// <item>At creation the flash reads erased (0xFF) and the user row holds the factory defaults (no EEPROM
    /// section, no boot protection); a test sets the fuses by writing the user row.</item>
    /// <item>A wrong CMDEX sets STATUS.PROGE and INTFLAG.ERROR. READY is always set. PARAM gives the page count
    /// and the 64-byte page size; LOCK reads all regions unlocked.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_NVMCTRL : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_NVMCTRL(IMachine machine, MappedMemory flash, MappedMemory auxiliary = null, long auxiliaryBase = 0x00800000) : base(machine, 0x100)
        {
            this.flash = flash;
            this.auxiliary = auxiliary;
            this.auxiliaryBase = auxiliaryBase;
            IRQ = new GPIO();
            // factory state, before any program is loaded: the flash erased, the user row with its defaults
            // (BOOTPROT and EEPROM size 0, BOD33 settings), the software calibration with no valid values
            for(long i = 0; i < flash.Size; i += 4)
            {
                flash.WriteDoubleWord(i, 0xFFFFFFFF);
            }
            if(auxiliary != null)
            {
                for(long i = 0; i < auxiliary.Size; i += 4)
                {
                    auxiliary.WriteDoubleWord(i, 0xFFFFFFFF);
                }
                auxiliary.WriteDoubleWord(UserRow - auxiliaryBase, 0xD8E0C7FF);
                auxiliary.WriteDoubleWord(UserRow - auxiliaryBase + 4, 0xFFFFFC5D);
            }
            Define(0x00, 2, () => 0, (value, mask) => Command(value), "CTRLA");
            DefineStore(0x04, 4, 0x0007_039E, 0, name: "CTRLB");
            Define(0x08, 4, () => (uint)(flash.Size / PageSize) | (3u << 16), (_, __) => { }, "PARAM");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x0C, 0x10, 0x14, 1, interruptEnable, () => 1u | (error ? 2u : 0), value =>
            {
                if((value & 2) != 0)
                {
                    error = false;
                }
            });
            Define(0x18, 2, () => status, (value, mask) => status &= ~(value & mask & 0x1E), "STATUS");
            address = DefineStore(0x1C, 4, 0x003F_FFFF, 0, name: "ADDR");
            Define(0x20, 2, () => 0xFFFF, (_, __) => { }, "LOCK");
        }

        public override void Reset()
        {
            base.Reset();
            status = 0;
            error = false;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        protected override void UpdateInterrupts()
        {
            IRQ.Set((interruptEnable.Value & (1u | (error ? 2u : 0))) != 0);
        }

        private void Command(uint value)
        {
            var command = value & 0x7F;
            if(((value >> 8) & 0xFF) != 0xA5)
            {
                this.Log(LogLevel.Warning, "Command 0x{0:X} without the 0xA5 key", command);
                status |= 1u << 2;   // PROGE
                error = true;
                UpdateInterrupts();
                return;
            }
            var byteAddress = (long)address.Value * 2;
            switch(command)
            {
            case 0x02: // ER
            {
                var row = byteAddress & ~(long)(RowSize - 1);
                if(row + RowSize > flash.Size)
                {
                    this.Log(LogLevel.Warning, "Erase row 0x{0:X} outside the flash", row);
                    status |= 1u << 2;
                    error = true;
                    break;
                }
                for(var i = 0; i < RowSize; i += 4)
                {
                    flash.WriteDoubleWord(row + i, 0xFFFFFFFF);
                }
                this.Log(LogLevel.Debug, "Erased row 0x{0:X}", row);
                break;
            }
            case 0x05: // EAR
                if(auxiliary != null)
                {
                    var row = (byteAddress - auxiliaryBase) & ~(long)(RowSize - 1);
                    if(row >= 0 && row + RowSize <= auxiliary.Size)
                    {
                        for(var i = 0; i < RowSize; i += 4)
                        {
                            auxiliary.WriteDoubleWord(row + i, 0xFFFFFFFF);
                        }
                    }
                }
                break;
            case 0x04: // WP
            case 0x06: // WAP
            case 0x0A: // WL (not on D1x, accepted)
            case 0x40: // LR
            case 0x41: // UR
            case 0x42: // SPRM
            case 0x43: // CPRM
            case 0x44: // PBC
            case 0x45: // SSB
            case 0x46: // INVALL
                break;
            default:
                this.Log(LogLevel.Warning, "Unknown command 0x{0:X}", command);
                status |= 1u << 2;
                error = true;
                break;
            }
            UpdateInterrupts();
        }

        private uint status;
        private bool error;
        private readonly Store interruptEnable;
        private readonly Store address;
        private readonly MappedMemory flash;
        private readonly MappedMemory auxiliary;
        private readonly long auxiliaryBase;

        private const long UserRow = 0x00804000;
        private const int PageSize = 64;
        private const int RowSize = 4 * PageSize;
    }

    /// <summary>
    /// DSU of the SAM D09/D10/D11 (DS40001707 chapter 13): DID (the part), and the CRC32 command over a memory range
    /// (ADDR, LENGTH in bytes, DATA the initial value and then the result, reflected IEEE 802.3 without the final
    /// inversion); STATUSA.DONE (write one to clear). The CoreSight ROM table reads as on the part.
    /// </summary>
    public class SAMD1x_DSU : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_DSU(IMachine machine, uint deviceId = 0x10020100) : base(machine, 0x2000)
        {
            sysbus = machine.GetSystemBus(this);
            Define(0x0000, 1, () => 0, (value, mask) =>
            {
                if((value & mask & 4) != 0)
                {
                    Crc();
                }
            }, "CTRL");
            Define(0x0001, 1, () => statusA, (value, mask) => statusA &= ~(value & mask), "STATUSA");
            Define(0x0002, 1, () => 0x02, (_, __) => { }, "STATUSB");
            address = DefineStore(0x0004, 4, 0xFFFFFFFC, name: "ADDR");
            length = DefineStore(0x0008, 4, 0xFFFFFFFC, name: "LENGTH");
            data = DefineStore(0x000C, 4, name: "DATA");
            DefineStore(0x0010, 4, name: "DCC0");
            DefineStore(0x0014, 4, name: "DCC1");
            Define(0x0018, 4, () => deviceId, (_, __) => { }, "DID");
            Define(0x1000, 4, () => 0x9F0FC002, (_, __) => { }, "ENTRY0");
            Define(0x1004, 4, () => 0x00003003, (_, __) => { }, "ENTRY1");
            Define(0x1FCC, 4, () => 1, (_, __) => { }, "MEMTYPE");
            Define(0x1FD0, 4, () => 0x00, (_, __) => { }, "PID4");
            Define(0x1FE0, 4, () => 0xD0, (_, __) => { }, "PID0");
            Define(0x1FE4, 4, () => 0xFC, (_, __) => { }, "PID1");
            Define(0x1FE8, 4, () => 0x09, (_, __) => { }, "PID2");
            Define(0x1FF0, 4, () => 0x0D, (_, __) => { }, "CID0");
            Define(0x1FF4, 4, () => 0x10, (_, __) => { }, "CID1");
            Define(0x1FF8, 4, () => 0x05, (_, __) => { }, "CID2");
            Define(0x1FFC, 4, () => 0xB1, (_, __) => { }, "CID3");
        }

        public override void Reset()
        {
            base.Reset();
            statusA = 0;
        }

        private void Crc()
        {
            var crc = data.Value;
            for(uint i = 0; i < length.Value; i++)
            {
                crc ^= sysbus.ReadByte(address.Value + i, this);
                for(var bit = 0; bit < 8; bit++)
                {
                    crc = (crc & 1) != 0 ? (crc >> 1) ^ 0xEDB88320 : crc >> 1;
                }
            }
            data.Value = crc;
            statusA |= 1;
        }

        private uint statusA;
        private readonly Store address;
        private readonly Store length;
        private readonly Store data;
        private readonly IBusController sysbus;
    }

    /// <summary>PAC of the SAM D09/D10/D11: WPCLR / WPSET over the write-protect mask (kept; not enforced).</summary>
    public class SAMD1x_PAC : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_PAC(IMachine machine) : base(machine, 0x8)
        {
            var mask = NewStore();
            Define(0x0, 4, () => mask.Value, (value, m) => mask.Value &= ~(value & m), "WPCLR");
            Define(0x4, 4, () => mask.Value, (value, m) => mask.Value |= value & m, "WPSET");
        }
    }

    /// <summary>
    /// WDT of the SAM D09/D10/D11 (DS40001707 chapter 18), clocked by GCLK channel 3 (normally 1.024 kHz).
    /// <list type="bullet">
    /// <item>CONFIG.PER: the time-out is 8 x 2^PER clock cycles; CLEAR with 0xA5 restarts it, any other value
    /// resets the chip at once. Window mode (CTRL.WEN): a clear in the closed window (8 x 2^WINDOW cycles)
    /// resets.</item>
    /// <item>Early warning (EWCTRL.EWOFFSET, 8 x 2^EWOFFSET cycles; in window mode counted from the open
    /// window): INTFLAG.EW. A reset by the watchdog sets PM.RCAUSE.WDT.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_WDT : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_WDT(IMachine machine, SAMD1x_GCLK gclk, SAMD1x_PM pm = null) : base(machine, 0x10)
        {
            this.gclk = gclk;
            this.pm = pm;
            IRQ = new GPIO();
            timer = new LimitTimer(machine.ClockSource, 1024, this, "wdt", limit: uint.MaxValue, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            timer.LimitReached += OnLimit;
            control = DefineStore(0x0, 1, 0x86, 0, (_, __) => Restart(), "CTRL");
            config = DefineStore(0x1, 1, 0xFF, 0xBB, (_, __) => Restart(), "CONFIG");
            earlyWarning = DefineStore(0x2, 1, 0x0F, 0x0B, name: "EWCTRL");
            interruptEnable = NewStore();
            DefineInterruptRegisters(0x4, 0x5, 0x6, 1, interruptEnable, () => warned ? 1u : 0u, value =>
            {
                if((value & 1) != 0)
                {
                    warned = false;
                }
            });
            Define(0x7, 1, () => 0, (_, __) => { }, "STATUS");
            Define(0x8, 1, () => 0, (value, mask) => Clear(value & 0xFF), "CLEAR");
            gclk.ClocksChanged += () => { if(Enabled) { timer.Frequency = Frequency; } };
        }

        public override void Reset()
        {
            base.Reset();
            timer.Reset();
            warned = false;
            phase = Phase.Off;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        protected override void UpdateInterrupts()
        {
            IRQ.Set(warned && (interruptEnable.Value & 1) != 0);
        }

        private bool Enabled => control.Bit(1);

        private bool WindowMode => control.Bit(2);

        private ulong Frequency => (ulong)Math.Max(gclk.ChannelFrequency(3), 1);

        private ulong Cycles(uint exponent) => 8UL << (int)Math.Min(exponent, 11);

        private void Restart()
        {
            if(!Enabled)
            {
                timer.Enabled = false;
                phase = Phase.Off;
                return;
            }
            timer.Frequency = Frequency;
            if(WindowMode)
            {
                Start(Phase.Closed, Cycles(config.Field(4, 4)));
            }
            else
            {
                StartOpen();
            }
        }

        private void StartOpen()
        {
            var period = Cycles(config.Field(0, 4));
            var warning = Cycles(earlyWarning.Field(0, 4));
            if(warning < period)
            {
                openRemaining = period - warning;
                Start(Phase.Warning, warning);
            }
            else
            {
                Start(Phase.Open, period);
            }
        }

        private void Start(Phase next, ulong cycles)
        {
            phase = next;
            timer.Enabled = false;
            timer.Value = 0;
            timer.Limit = cycles;
            timer.Enabled = true;
        }

        private void Clear(uint key)
        {
            if(!Enabled)
            {
                return;
            }
            if(key != 0xA5)
            {
                this.Log(LogLevel.Info, "Clear with 0x{0:X}: reset", key);
                ResetChip();
                return;
            }
            if(WindowMode && phase == Phase.Closed)
            {
                this.Log(LogLevel.Info, "Clear in the closed window: reset");
                ResetChip();
                return;
            }
            Restart();
        }

        private void OnLimit()
        {
            switch(phase)
            {
            case Phase.Closed:
                StartOpen();
                break;
            case Phase.Warning:
                warned = true;
                UpdateInterrupts();
                Start(Phase.Open, openRemaining);
                break;
            case Phase.Open:
                this.Log(LogLevel.Info, "Time-out: reset");
                ResetChip();
                break;
            }
        }

        private void ResetChip()
        {
            timer.Enabled = false;
            phase = Phase.Off;
            pm?.SetResetCause(5);
            machine.RequestReset();
        }

        private bool warned;
        private Phase phase;
        private ulong openRemaining;
        private readonly LimitTimer timer;
        private readonly Store control;
        private readonly Store config;
        private readonly Store earlyWarning;
        private readonly Store interruptEnable;
        private readonly SAMD1x_GCLK gclk;
        private readonly SAMD1x_PM pm;

        private enum Phase
        {
            Off,
            Closed,
            Warning,
            Open,
        }
    }
}
