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

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// DMAC of the SAM D09/D10/D11 (DS40001707 chapter 23): six channels driven by descriptors in SRAM.
    /// <list type="bullet">
    /// <item>BASEADDR holds the first descriptor of each channel (16 bytes: BTCTRL, BTCNT, SRCADDR, DSTADDR,
    /// DESCADDR); an incrementing address is the end of its block. WRBADDR gets the working descriptor back after
    /// each block. Linked descriptors (DESCADDR) continue the transfer.</item>
    /// <item>CHID selects the channel behind CHCTRLA/CHCTRLB/CHINTENCLR/CHINTENSET/CHINTFLAG/CHSTATUS.
    /// TRIGACT: block, beat or transaction per trigger. Triggers: SWTRIGCTRL, the peripherals (TRIGSRC, as
    /// <c>DMAC_ID_*</c>; their request is a level the DMAC reads after each beat), an event (EVACT TRIG).</item>
    /// <item>BLOCKACT: interrupt (TCMPL), suspend (SUSP), or both; a block with DESCADDR 0 ends the channel.
    /// CHCTRLB.CMD suspends / resumes. INTPEND, INTSTATUS, BUSYCH, PENDCH and ACTIVE report the channels.
    /// EVOSEL events go to EVSYS (generator 20 + channel) when CHCTRLB.EVOE.</item>
    /// <item>CRC (CTRL.CRCENABLE): CRC-16 CCITT or CRC-32 (IEEE 802.3) over CRCDATAIN writes (CRCSRC I/O) or the
    /// beats of a channel (CRCSRC 0x20 + n), beat size CRCBEATSIZE. CRCCHKSUM is the initial value (0xFFFF /
    /// 0xFFFFFFFF) and then the checksum (CRC-32 reads the raw register while CRCBUSY is set and the bit-reversed complement, the standard value, after it is cleared); CRCSTATUS.CRCBUSY
    /// (write one to clear), CRCZERO.</item>
    /// </list>
    /// </summary>
    public class SAMD1x_DMAC : SAMD1x_Peripheral, IKnownSize
    {
        public SAMD1x_DMAC(IMachine machine, SAMD1x_EVSYS evsys = null) : base(machine, 0x50)
        {
            this.evsys = evsys;
            sysbus = machine.GetSystemBus(this);
            IRQ = new GPIO();
            for(var i = 0; i < Channels; i++)
            {
                channels[i] = new Channel();
                var index = i;
                // EVSYS users 0-3 are the event inputs of channels 0-3
                if(index < 4)
                {
                    evsys?.RegisterUser(index, () => OnEvent(index));
                }
            }
            control = DefineStore(0x00, 2, 0x0F07, 0, (_, value) =>
            {
                if((value & 1) != 0)
                {
                    Reset();
                    return;
                }
                RunAll();
            }, "CTRL");
            crcControl = DefineStore(0x02, 2, 0x3F0F, name: "CRCCTRL");
            Define(0x04, 4, () => 0, (value, mask) =>
            {
                if(CrcEnabled && crcControl.Field(8, 6) == 1)
                {
                    CrcInput(value, (int)crcControl.Field(0, 2));
                }
            }, "CRCDATAIN");
            // CRC-32 reads the hardware register (MSB-first: the bit reverse of the reflected value kept here) while
            // CRCBUSY is set, and bit-reversed and complemented (the standard checksum) once CRCBUSY is cleared
            Define(0x08, 4, () => IsCrc32 ? (crcBusy ? BitReverse(crc) : ~crc) : crc & 0xFFFF,
                (value, mask) => crc = IsCrc32 ? BitReverse((BitReverse(crc) & ~mask) | (value & mask)) : (crc & ~mask) | (value & mask), "CRCCHKSUM");
            Define(0x0C, 1, () => (crcBusy ? 1u : 0) | (CrcValue == 0 ? 2u : 0), (value, mask) =>
            {
                if((value & mask & 1) != 0)
                {
                    crcBusy = false;
                }
            }, "CRCSTATUS");
            DefineStore(0x0D, 1, 0x01, name: "DBGCTRL");
            DefineStore(0x0E, 1, 0x3F, 0x15, name: "QOSCTRL");
            Define(0x10, 4, () => softwareTrigger, (value, mask) =>
            {
                softwareTrigger |= value & mask & ((1u << Channels) - 1);
                RunAll();
            }, "SWTRIGCTRL");
            DefineStore(0x14, 4, name: "PRICTRL0");
            Define(0x20, 2, () => InterruptPending, (value, mask) =>
            {
                // writing a flag with the channel ID clears it
                var ch = channels[value & 0xF];
                if((value & mask & (1u << 8)) != 0)
                {
                    ch.Flags &= ~1u;
                }
                if((value & mask & (1u << 9)) != 0)
                {
                    ch.Flags &= ~2u;
                }
                if((value & mask & (1u << 10)) != 0)
                {
                    ch.Flags &= ~4u;
                }
                UpdateInterrupts();
            }, "INTPEND");
            Define(0x24, 4, () => Map(c => (c.Flags & c.InterruptEnable) != 0), (_, __) => { }, "INTSTATUS");
            Define(0x28, 4, () => Map(c => c.Busy), (_, __) => { }, "BUSYCH");
            Define(0x2C, 4, () => Map(c => c.Pending), (_, __) => { }, "PENDCH");
            Define(0x30, 4, () => 0, (_, __) => { }, "ACTIVE");
            baseAddress = DefineStore(0x34, 4, 0xFFFF_FFF0, name: "BASEADDR");
            writeBackAddress = DefineStore(0x38, 4, 0xFFFF_FFF0, name: "WRBADDR");
            Define(0x3F, 1, () => (uint)channelSelect, (value, mask) => channelSelect = (int)(value & 0xF) % Channels, "CHID");
            Define(0x40, 1, () => Selected.ControlA, (value, mask) => WriteControlA(Selected, channelSelect, value & mask), "CHCTRLA");
            Define(0x44, 4, () => Selected.ControlB, (value, mask) => WriteControlB(Selected, channelSelect, (Selected.ControlB & ~mask) | (value & mask)), "CHCTRLB");
            Define(0x4C, 1, () => Selected.InterruptEnable, (value, mask) => { Selected.InterruptEnable &= ~(value & mask); UpdateInterrupts(); }, "CHINTENCLR");
            Define(0x4D, 1, () => Selected.InterruptEnable, (value, mask) => { Selected.InterruptEnable |= value & mask & 7; UpdateInterrupts(); }, "CHINTENSET");
            Define(0x4E, 1, () => Selected.Flags, (value, mask) => { Selected.Flags &= ~(value & mask); UpdateInterrupts(); }, "CHINTFLAG");
            Define(0x4F, 1, () => (Selected.Pending ? 1u : 0) | (Selected.Busy ? 2u : 0) | (Selected.FetchError ? 4u : 0), (_, __) => { }, "CHSTATUS");
        }

        public override void Reset()
        {
            base.Reset();
            for(var i = 0; i < Channels; i++)
            {
                channels[i] = new Channel();
            }
            softwareTrigger = 0;
            channelSelect = 0;
            crc = 0;
            crcBusy = false;
            IRQ.Unset();
        }

        public GPIO IRQ { get; }

        /// <summary>A peripheral's request line <paramref name="trigger"/> (DMAC_ID_*): <paramref name="active"/> reads it.</summary>
        public void RegisterTrigger(int trigger, Func<bool> active)
        {
            if(trigger > 0)
            {
                triggers[trigger] = active;
            }
        }

        /// <summary>The request line <paramref name="trigger"/> may have changed.</summary>
        public void TriggerChanged(int trigger)
        {
            if(trigger <= 0)
            {
                return;
            }
            for(var i = 0; i < Channels; i++)
            {
                if(channels[i].Enabled && (int)((channels[i].ControlB >> 8) & 0x3F) == trigger)
                {
                    Run(i);
                }
            }
        }

        protected override void UpdateInterrupts()
        {
            var any = false;
            foreach(var c in channels)
            {
                any |= (c.Flags & c.InterruptEnable) != 0;
            }
            IRQ.Set(any);
        }

        private Channel Selected => channels[channelSelect];

        private bool CrcEnabled => control.Bit(2);

        private bool IsCrc32 => crcControl.Field(2, 2) == 1;

        private static uint BitReverse(uint value)
        {
            uint result = 0;
            for(var i = 0; i < 32; i++)
            {
                result = (result << 1) | ((value >> i) & 1);
            }
            return result;
        }

        private uint CrcValue => IsCrc32 ? ~crc : crc & 0xFFFF;

        /// <summary>One beat into the CRC: its bytes, least significant first.</summary>
        private void CrcInput(uint data, int beatSize)
        {
            crcBusy = true;
            var bytes = 1 << beatSize;
            for(var i = 0; i < bytes; i++)
            {
                var b = (data >> (8 * i)) & 0xFF;
                if(IsCrc32)
                {
                    // IEEE 802.3, reflected; CRCCHKSUM reads the complement (the usual final inversion)
                    crc ^= b;
                    for(var bit = 0; bit < 8; bit++)
                    {
                        crc = (crc & 1) != 0 ? (crc >> 1) ^ 0xEDB88320 : crc >> 1;
                    }
                }
                else
                {
                    // CRC-16 CCITT, MSB first
                    crc ^= b << 8;
                    for(var bit = 0; bit < 8; bit++)
                    {
                        crc = (crc & 0x8000) != 0 ? ((crc << 1) ^ 0x1021) & 0xFFFF : (crc << 1) & 0xFFFF;
                    }
                }
            }
        }

        private bool DmaEnabled => control.Bit(1);

        private uint InterruptPending
        {
            get
            {
                for(var i = 0; i < Channels; i++)
                {
                    var c = channels[i];
                    if((c.Flags & c.InterruptEnable) != 0 || c.Flags != 0)
                    {
                        return (uint)i | ((c.Flags & 7) << 8) | (c.FetchError ? 1u << 13 : 0) | (c.Busy ? 1u << 14 : 0) | (c.Pending ? 1u << 15 : 0);
                    }
                }
                return 0;
            }
        }

        private uint Map(Func<Channel, bool> predicate)
        {
            uint result = 0;
            for(var i = 0; i < Channels; i++)
            {
                result |= predicate(channels[i]) ? 1u << i : 0;
            }
            return result;
        }

        private void WriteControlA(Channel c, int index, uint value)
        {
            if((value & 1) != 0)
            {
                channels[index] = new Channel();
                UpdateInterrupts();
                return;
            }
            var enable = (value & 2) != 0;
            c.ControlA = value & 0x42;
            if(enable && !c.Enabled)
            {
                c.Enabled = true;
                c.Suspended = false;
                c.FetchError = false;
                if(!LoadDescriptor(c, (uint)(baseAddress.Value + 16 * index)))
                {
                    return;
                }
                Run(index);
            }
            else if(!enable)
            {
                c.Enabled = false;
                c.Busy = false;
                c.Pending = false;
                softwareTrigger &= ~(1u << index);
            }
        }

        private void WriteControlB(Channel c, int index, uint value)
        {
            c.ControlB = value & 0x00C0_3F7F;
            switch((value >> 24) & 3)
            {
            case 1:
                c.Suspended = true;
                c.Flags |= 4;
                UpdateInterrupts();
                break;
            case 2:
                if(c.Suspended)
                {
                    c.Suspended = false;
                    Run(index);
                }
                break;
            }
        }

        private bool LoadDescriptor(Channel c, uint address)
        {
            c.Control = sysbus.ReadWord(address, this);
            c.Count = sysbus.ReadWord(address + 2, this);
            c.Source = sysbus.ReadDoubleWord(address + 4, this);
            c.Destination = sysbus.ReadDoubleWord(address + 8, this);
            c.Next = sysbus.ReadDoubleWord(address + 12, this);
            c.BeatIndex = 0;
            if((c.Control & 1) == 0)
            {
                this.Log(LogLevel.Warning, "Descriptor at 0x{0:X} is not valid", address);
                c.FetchError = true;
                c.Flags |= 1;   // TERR
                c.Enabled = false;
                UpdateInterrupts();
                return false;
            }
            return true;
        }

        private void WriteBack(Channel c, int index)
        {
            var address = (uint)(writeBackAddress.Value + 16 * index);
            if(address == 0)
            {
                return;
            }
            sysbus.WriteWord(address, (ushort)c.Control, this);
            sysbus.WriteWord(address + 2, (ushort)(c.Count - c.BeatIndex), this);
            sysbus.WriteDoubleWord(address + 4, c.Source, this);
            sysbus.WriteDoubleWord(address + 8, c.Destination, this);
            sysbus.WriteDoubleWord(address + 12, c.Next, this);
        }

        private void OnEvent(int index)
        {
            var c = channels[index];
            // EVACT 1: TRIG; 2: CTRIG
            if((c.ControlB & 0x7) != 0 && (c.ControlB & 8) != 0)
            {
                c.EventTrigger = true;
                Run(index);
            }
        }

        private void RunAll()
        {
            for(var i = 0; i < Channels; i++)
            {
                Run(i);
            }
        }

        /// <summary>Runs channel <paramref name="index"/> as far as its triggers allow (re-entrant calls just ask for another pass).</summary>
        private void Run(int index)
        {
            if(running)
            {
                rerun = true;
                return;
            }
            running = true;
            try
            {
                do
                {
                    rerun = false;
                    for(var i = 0; i < Channels; i++)
                    {
                        Step(i);
                    }
                }
                while(rerun);
            }
            finally
            {
                running = false;
            }
        }

        private void Step(int index)
        {
            var c = channels[index];
            var guard = 0;
            while(DmaEnabled && c.Enabled && !c.Suspended && guard++ < 0x20000)
            {
                var trigger = (int)((c.ControlB >> 8) & 0x3F);
                var action = (c.ControlB >> 22) & 3;
                var software = (softwareTrigger & (1u << index)) != 0;
                var peripheral = trigger != 0 && triggers.TryGetValue(trigger, out var active) && active();
                if(!c.Busy && !software && !peripheral && !c.EventTrigger)
                {
                    c.Pending = false;
                    return;
                }
                // a block or transaction trigger runs everything; a beat trigger one beat
                if(software || c.EventTrigger)
                {
                    softwareTrigger &= ~(1u << index);
                    c.EventTrigger = false;
                    c.Busy = true;
                }
                else if(peripheral)
                {
                    c.Busy = action != 2 || c.Busy;
                }
                if(action == 2 && !software && !peripheral && !c.Busy)
                {
                    return;
                }
                var beats = (action == 2 && !software) ? 1 : (int)(c.Count - c.BeatIndex);
                for(var i = 0; i < beats && c.BeatIndex < c.Count; i++)
                {
                    Beat(c);
                }
                if(action == 2)
                {
                    c.Busy = false;
                }
                if(c.BeatIndex >= c.Count)
                {
                    if(!EndOfBlock(c, index, action))
                    {
                        return;
                    }
                }
                else if(action == 2 && !(triggers.TryGetValue(trigger, out var again) && again()))
                {
                    c.Pending = false;
                    return;
                }
            }
        }

        private void Beat(Channel c)
        {
            var size = 1u << (int)((c.Control >> 8) & 3);
            var step = 1u << (int)((c.Control >> 13) & 7);
            var sourceIncrement = (c.Control & (1u << 10)) != 0;
            var destinationIncrement = (c.Control & (1u << 11)) != 0;
            var stepOnSource = (c.Control & (1u << 12)) != 0;
            var sourceStride = sourceIncrement ? size * (stepOnSource ? step : 1) : 0;
            var destinationStride = destinationIncrement ? size * (stepOnSource ? 1 : step) : 0;
            // incrementing addresses are the end of the block
            var source = c.Source - sourceStride * c.Count + sourceStride * c.BeatIndex;
            var destination = c.Destination - destinationStride * c.Count + destinationStride * c.BeatIndex;
            uint data;
            switch(size)
            {
            case 1:
                data = sysbus.ReadByte(source, this);
                sysbus.WriteByte(destination, (byte)data, this);
                break;
            case 2:
                data = sysbus.ReadWord(source, this);
                sysbus.WriteWord(destination, (ushort)data, this);
                break;
            default:
                data = sysbus.ReadDoubleWord(source, this);
                sysbus.WriteDoubleWord(destination, data, this);
                break;
            }
            // CRCSRC 0x20 + n: the beats of channel n go through the CRC
            if(CrcEnabled && crcControl.Field(8, 6) == 0x20 + Array.IndexOf(channels, c))
            {
                CrcInput(data, (int)((c.Control >> 8) & 3));
            }
            c.BeatIndex++;
            // EVOSEL 3: an event per beat
            if(((c.Control >> 1) & 3) == 3)
            {
                Event(c);
            }
        }

        private bool EndOfBlock(Channel c, int index, uint action)
        {
            WriteBack(c, index);
            var blockAction = (c.Control >> 3) & 3;
            if(((c.Control >> 1) & 3) == 1)
            {
                Event(c);
            }
            if(blockAction == 1 || blockAction == 3)
            {
                c.Flags |= 2;   // TCMPL
            }
            if(c.Next == 0)
            {
                c.Enabled = false;
                c.Busy = false;
                c.Pending = false;
                c.ControlA &= ~2u;
                c.Flags |= 2;
                if(((c.Control >> 1) & 3) == 2)
                {
                    Event(c);
                }
                UpdateInterrupts();
                return false;
            }
            if(!LoadDescriptor(c, c.Next))
            {
                return false;
            }
            if(blockAction >= 2)
            {
                c.Suspended = true;
                c.Flags |= 4;
            }
            // a block trigger needs a new trigger for the next block; a transaction goes on
            if(action == 0)
            {
                c.Busy = false;
            }
            UpdateInterrupts();
            return true;
        }

        private void Event(Channel c)
        {
            if((c.ControlB & (1u << 4)) != 0)
            {
                var index = Array.IndexOf(channels, c);
                evsys?.Generate(20 + index);
            }
        }

        private uint crc;
        private bool crcBusy;
        private readonly Store crcControl;
        private bool running;
        private bool rerun;
        private uint softwareTrigger;
        private int channelSelect;
        private readonly Channel[] channels = new Channel[Channels];
        private readonly Dictionary<int, Func<bool>> triggers = new Dictionary<int, Func<bool>>();
        private readonly Store control;
        private readonly Store baseAddress;
        private readonly Store writeBackAddress;
        private readonly SAMD1x_EVSYS evsys;
        private readonly IBusController sysbus;

        private const int Channels = 6;

        private class Channel
        {
            public uint ControlA;
            public uint ControlB;
            public uint InterruptEnable;
            public uint Flags;
            public bool Enabled;
            public bool Suspended;
            public bool Busy;
            public bool Pending;
            public bool FetchError;
            public bool EventTrigger;
            public uint Control;
            public uint Count;
            public uint Source;
            public uint Destination;
            public uint Next;
            public uint BeatIndex;
        }
    }
}
