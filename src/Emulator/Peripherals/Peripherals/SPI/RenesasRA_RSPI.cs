//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.SPI
{
    /// <summary>
    /// The RSPI of the Renesas Synergy S7 and RA6M1-M3 (master mode): SPCR 0x00 (SPE bit 6, SPTIE 5, SPRIE 7, SPEIE 4,
    /// MSTR 3), SPSR 0x03 (SPRF bit 7, SPTEF bit 5: a transfer completes as soon as SPDR is written), SPDR 0x04 (a write
    /// sends the frame, a read returns the last frame received), SPCMD0 0x10 (SPB bits 8-11: 8, 16, 24 or 32-bit
    /// frames, sent most significant byte first), the other registers stored. The selected peripheral is the one
    /// registered; clearing SPE ends the transmission. ReceiveIRQ (SPRI), TransmitIRQ (SPTI) and IdleIRQ (SPII) pulse
    /// after each frame when enabled.
    /// </summary>
    public class RenesasRA_RSPI : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IBytePeripheral,
        IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public RenesasRA_RSPI(IMachine machine) : base(machine)
        {
            Reset();
        }

        public GPIO ReceiveIRQ { get; } = new GPIO();

        public GPIO TransmitIRQ { get; } = new GPIO();

        public GPIO IdleIRQ { get; } = new GPIO();

        public long Size => 0x100;

        public override void Reset()
        {
            System.Array.Clear(regs, 0, regs.Length);
            regs[0x02] = 0;
            regs[0x03] = 0x20;                       // SPTEF
            regs[0x10] = 0x0D;                       // SPCMD0 = 0x070D: 8-bit frames
            regs[0x11] = 0x07;
            received = 0;
        }

        public byte ReadByte(long offset)
        {
            if(offset >= 0x04 && offset < 0x08)
            {
                return (byte)(received >> (int)(8 * (offset - 4)));
            }
            return offset < regs.Length ? regs[offset] : (byte)0;
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset == 0x04)
            {
                Send(value);
                return;
            }
            if(offset >= regs.Length)
            {
                return;
            }
            if(offset == 0x03)
            {
                regs[0x03] = (byte)((regs[0x03] & value) | 0x20);    // flags clear by writing 0; SPTEF stays set
                return;
            }
            var wasEnabled = (regs[0x00] & 0x40) != 0;
            regs[offset] = value;
            if(offset == 0x00 && wasEnabled && (value & 0x40) == 0)
            {
                RegisteredPeripheral?.FinishTransmission();
            }
        }

        public ushort ReadWord(long offset) => (ushort)(ReadByte(offset) | ReadByte(offset + 1) << 8);

        public void WriteWord(long offset, ushort value)
        {
            if(offset == 0x04)
            {
                Send(value);
                return;
            }
            WriteByte(offset, (byte)value);
            WriteByte(offset + 1, (byte)(value >> 8));
        }

        public uint ReadDoubleWord(long offset) => (uint)(ReadWord(offset) | ReadWord(offset + 2) << 16);

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0x04)
            {
                Send(value);
                return;
            }
            WriteWord(offset, (ushort)value);
            WriteWord(offset + 2, (ushort)(value >> 16));
        }

        private int FrameBytes
        {
            get
            {
                var spb = regs[0x11] & 0xF;
                switch(spb)
                {
                case 0xF:
                    return 2;
                case 0x1:
                    return 3;
                case 0x2: case 0x3:
                    return 4;
                default:
                    return 1;
                }
            }
        }

        private void Send(uint value)
        {
            var peripheral = RegisteredPeripheral;
            var count = FrameBytes;
            uint result = 0;
            for(var i = count - 1; i >= 0; i--)
            {
                var b = peripheral?.Transmit((byte)(value >> (8 * i))) ?? 0;
                result = (result << 8) | b;
            }
            if(peripheral == null)
            {
                this.Log(LogLevel.Noisy, "no peripheral: frame 0x{0:X} dropped", value);
            }
            received = result;
            regs[0x03] |= 0xA0;                      // SPRF, SPTEF
            if((regs[0x00] & 0x80) != 0)
            {
                ReceiveIRQ.Blink();
            }
            if((regs[0x00] & 0x20) != 0)
            {
                TransmitIRQ.Blink();
            }
            if((regs[0x0F] & 0x04) != 0)             // SPCR2.SPIIE
            {
                IdleIRQ.Blink();
            }
        }

        private readonly byte[] regs = new byte[0x20];
        private uint received;
    }
}
