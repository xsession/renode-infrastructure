//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.SD
{
    /// <summary>An SDIO card (a Wi-Fi chip) behind an SDIO host: commands and CMD53 data.</summary>
    public interface ISdioCard : IPeripheral
    {
        /// <summary>A command with its argument; the 32-bit response, or null when the card does not answer.</summary>
        uint? Command(int index, uint argument);

        /// <summary>CMD53 read (the argument as sent) of <paramref name="length"/> bytes (block-rounded by the host).</summary>
        byte[] ReadData(uint argument, int length);

        /// <summary>CMD53 write (the argument as sent).</summary>
        void WriteData(uint argument, byte[] data);
    }

    /// <summary>
    /// STM32H7 SDMMC host with an SDIO card: POWER, CLKCR, ARGR, CMDR (CPSMEN starts the command; CMDTRANS with CMD53
    /// starts the data path), RESPCMDR, RESP1-4, DTIMER, DLENR, DCTRL (DTDIR), DCNTR, STAR (CMDREND, CMDSENT, CTIMEOUT,
    /// DATAEND, DBCKEND, SDIOIT; CPSMACT/DPSMACT never set as commands complete at once), ICR, MASKR, IDMACTRL/IDMABASE0
    /// (single-buffer IDMA moves the whole DLEN). An interrupt is raised for STAR &amp; MASKR. The card is registered on
    /// the host (<see cref="ISdioCard"/>); <see cref="CardInterrupt"/> sets SDIOIT.
    /// </summary>
    public class STM32H7_SDMMC : NullRegistrationPointPeripheralContainer<ISdioCard>, IDoubleWordPeripheral, IKnownSize
    {
        public STM32H7_SDMMC(IMachine machine) : base(machine)
        {
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }

        public long Size => 0x400;

        public override void Reset()
        {
            power = clkcr = arg = cmd = respcmd = dtimer = dlen = dctrl = sta = mask = idmactrl = idmabase0 = idmabase1 = idmabsize = 0;
            resp = new uint[4];
            IRQ.Unset();
        }

        public void CardInterrupt()
        {
            sta |= SdioIt;
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return power;
            case 0x04: return clkcr;
            case 0x08: return arg;
            case 0x0C: return cmd;
            case 0x10: return respcmd;
            case 0x14: return resp[0];
            case 0x18: return resp[1];
            case 0x1C: return resp[2];
            case 0x20: return resp[3];
            case 0x24: return dtimer;
            case 0x28: return dlen;
            case 0x2C: return dctrl;
            case 0x30: return 0;
            case 0x34: return sta;
            case 0x3C: return mask;
            case 0x50: return idmactrl;
            case 0x54: return idmabsize;
            case 0x58: return idmabase0;
            case 0x5C: return idmabase1;
            case 0x3FC: return 0x00000012;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00: power = value; break;
            case 0x04: clkcr = value; break;
            case 0x08: arg = value; break;
            case 0x0C:
                cmd = value;
                if((value & (1u << 12)) != 0)
                {
                    Execute();
                }
                break;
            case 0x24: dtimer = value; break;
            case 0x28: dlen = value & 0x1FFFFFF; break;
            case 0x2C: dctrl = value; break;
            case 0x38: sta &= ~value; Update(); break;
            case 0x3C: mask = value; Update(); break;
            case 0x50: idmactrl = value; break;
            case 0x54: idmabsize = value; break;
            case 0x58: idmabase0 = value; break;
            case 0x5C: idmabase1 = value; break;
            }
        }

        private void Execute()
        {
            var index = (int)(cmd & 0x3F);
            var waitResponse = (cmd >> 8) & 3;
            var transfer = (cmd & (1u << 6)) != 0;
            var card = RegisteredPeripheral;
            var r = card?.Command(index, arg);
            if(waitResponse == 0)
            {
                sta |= CmdSent;
            }
            else if(r == null)
            {
                sta |= CTimeout;
            }
            else
            {
                resp[0] = r.Value;
                respcmd = (uint)index;
                sta |= CmdRend;
            }
            if(transfer && card != null && r != null && index == 53)
            {
                var toHost = (dctrl & 2) != 0;
                var length = (int)dlen;
                var bus = Machine.GetSystemBus(this);
                if(toHost)
                {
                    var data = card.ReadData(arg, length) ?? new byte[0];
                    if(data.Length < length)
                    {
                        data = data.Concat(new byte[length - data.Length]).ToArray();
                    }
                    bus.WriteBytes(data, idmabase0, length);
                }
                else
                {
                    var data = bus.ReadBytes(idmabase0, length);
                    card.WriteData(arg, data);
                }
                sta |= DataEnd | DBckEnd;
            }
            Update();
        }

        private void Update()
        {
            IRQ.Set((sta & mask) != 0);
        }

        private const uint CTimeout = 1u << 2;
        private const uint CmdRend = 1u << 6;
        private const uint CmdSent = 1u << 7;
        private const uint DataEnd = 1u << 8;
        private const uint DBckEnd = 1u << 10;
        private const uint SdioIt = 1u << 22;

        private uint power, clkcr, arg, cmd, respcmd, dtimer, dlen, dctrl, sta, mask, idmactrl, idmabase0, idmabase1, idmabsize;
        private uint[] resp;
    }
}
