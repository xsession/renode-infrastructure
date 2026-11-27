//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Time;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.MTD
{
    /// <summary>
    /// In-application programming of the NXP LPC8xx boot ROM (UM10601 chapter 23), in place of the ROM code.
    /// <list type="bullet">
    /// <item>The ROM memory (<c>rom</c>) gets a stub at the IAP entry (0x1FFF1FF1). The stub stores the command
    /// and result table pointers into this peripheral (offsets 0 and 4) and returns. The second store runs the
    /// command.</item>
    /// <item>Commands: 50 Prepare sectors, 51 Copy RAM to flash (64-1024 bytes, on prepared sectors),
    /// 52 Erase sectors, 53 Blank check (offset and contents of the first non-blank word), 54 Read part ID,
    /// 55 Read boot code version, 56 Compare, 57 Reinvoke ISP, 58 Read UID, 59 Erase pages, 70 Read
    /// signature (the flash controller's signature over the whole flash).</item>
    /// <item>ISP (UM10601 chapter 24): IAP 57, the ISP pin (<c>ispPin</c>, PIO0_12) low at a reset, or
    /// <see cref="EnterIsp"/> halt the core and hand USART0 (<c>usart</c>) to the ROM's UART protocol. That is the
    /// '?' / "Synchronized" / clock handshake, then the commands U (unlock 23130), B, A (echo), W/R (binary
    /// data), P, C, E, I, J, K, M, N, S (CRC-32 of a range) and G (go: the core starts at the address). C, E and G
    /// need the unlock.</item>
    /// <item>Status codes as in the ROM: 0 success, 1 invalid command, 2/3 bad source/destination address,
    /// 6 bad count, 7 invalid sector, 8 sector not blank, 9 sector not prepared, 10 compare error.</item>
    /// </list>
    /// </summary>
    public class LPC8xx_IAP : IDoubleWordPeripheral, IKnownSize
    {
        public LPC8xx_IAP(IMachine machine, MappedMemory rom, MappedMemory flash, MappedMemory sram,
            Miscellaneous.LPC8xx_FlashController flashController = null, uint partId = 0x00008122, uint bootVersion = 0x0D01,
            int sectorSize = 1024, int pageSize = 64, UART.LPC8xx_USART usart = null, ICPU cpu = null,
            GPIOPort.LPC8xx_GPIO gpio = null, int ispPin = 12) : base()
        {
            this.usart = usart;
            this.cpu = cpu;
            this.gpio = gpio;
            this.ispPin = ispPin;
            this.machine = machine;
            this.rom = rom;
            this.flash = flash;
            this.sram = sram;
            this.flashController = flashController;
            this.partId = partId;
            this.bootVersion = bootVersion;
            this.sectorSize = sectorSize;
            this.pageSize = pageSize;
            sysbus = machine.GetSystemBus(this);
            WriteStub();
        }

        public void Reset()
        {
            preparedFirst = preparedLast = -1;
            WriteStub();
            LeaveIsp();
            // the boot ROM enters ISP when the ISP pin is low at reset
            if(gpio != null && !gpio.GetPinLevel(ispPin))
            {
                this.Log(LogLevel.Info, "ISP pin low at reset");
                // after the core's own reset (which loads PC and resumes it): the first microsecond is the ROM's
                machine.ScheduleAction(TimeInterval.FromMicroseconds(1), _ =>
                {
                    // the core never leaves the ROM: park it on a loop there (halted too)
                    cpu.PC = (uint)(sysbus.GetRegistrationPoints(rom).First().Range.StartAddress + IspLoopOffset);
                    EnterIsp();
                });
            }
        }

        /// <summary>The boot ROM's ISP takes over: the core halts, USART0 speaks the ISP protocol.</summary>
        public void EnterIsp()
        {
            if(usart == null || cpu == null)
            {
                this.Log(LogLevel.Warning, "ISP needs usart and cpu");
                return;
            }
            ((IHaltable)cpu).IsHalted = true;
            ispState = IspState.AutoBaud;
            line.Clear();
            echo = true;
            unlocked = false;
            usart.RomReceiver = OnIspCharacter;
            this.Log(LogLevel.Info, "ISP: waiting for the '?' autobaud character");
        }

        private void LeaveIsp()
        {
            if(usart != null)
            {
                usart.RomReceiver = null;
            }
            ispState = IspState.Off;
        }

        private void Send(string text)
        {
            foreach(var c in text)
            {
                usart.RomTransmit((byte)c);
            }
        }

        private void OnIspCharacter(byte value)
        {
            switch(ispState)
            {
            case IspState.AutoBaud:
                if(value == '?')
                {
                    Send("Synchronized\r\n");
                    ispState = IspState.Synchronizing;
                }
                return;
            case IspState.WriteData:
                sysbus.WriteByte(writeAddress++, value, this);
                if(--writeRemaining == 0)
                {
                    ispState = IspState.Command;
                }
                return;
            }
            // a line ends with CR, LF or both
            if(value == '\n' || value == '\r')
            {
                if(line.Length > 0)
                {
                    var text = line.ToString();
                    line.Clear();
                    OnIspLine(text);
                }
                return;
            }
            line.Append((char)value);
        }

        private void OnIspLine(string text)
        {
            switch(ispState)
            {
            case IspState.Synchronizing:
                if(text == "Synchronized")
                {
                    Send("Synchronized\r\nOK\r\n");
                    ispState = IspState.Clock;
                }
                return;
            case IspState.Clock:
                Send(text + "\r\nOK\r\n");
                ispState = IspState.Command;
                return;
            }
            if(echo)
            {
                Send(text + "\r\n");
            }
            var parts = text.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            if(parts.Length == 0)
            {
                return;
            }
            // G <address> T: Thumb mode (the only one a Cortex-M0+ has)
            if(parts[0] == "G" && parts.Length == 3)
            {
                if(parts[2] != "T")
                {
                    Send("12\r\n");
                    return;
                }
                parts = new[] { parts[0], parts[1] };
            }
            var args = new uint[parts.Length - 1];
            for(var i = 1; i < parts.Length; i++)
            {
                if(!uint.TryParse(parts[i], out args[i - 1]))
                {
                    Send("12\r\n");   // PARAM_ERROR
                    return;
                }
            }
            var result = new uint[5];
            switch(parts[0])
            {
            case "U":
                unlocked = args.Length == 1 && args[0] == 23130;
                Send(unlocked ? "0\r\n" : "16\r\n");   // INVALID_CODE
                return;
            case "B":
                Send("0\r\n");
                return;
            case "A":
                echo = args.Length == 1 && args[0] == 1;
                Send("0\r\n");
                return;
            case "W":
                if(args.Length != 2 || args[0] % 4 != 0 || args[1] % 4 != 0 || args[0] < SramBase || args[0] + args[1] > SramBase + sram.Size)
                {
                    Send("13\r\n");   // ADDR_ERROR
                    return;
                }
                Send("0\r\n");
                writeAddress = args[0];
                writeRemaining = args[1];
                if(writeRemaining > 0)
                {
                    ispState = IspState.WriteData;
                }
                return;
            case "R":
                if(args.Length != 2 || args[0] % 4 != 0 || args[1] % 4 != 0)
                {
                    Send("13\r\n");
                    return;
                }
                Send("0\r\n");
                for(uint i = 0; i < args[1]; i++)
                {
                    usart.RomTransmit(sysbus.ReadByte(args[0] + i, this));
                }
                return;
            case "P":
                Reply(Run(new uint[] { 50, Arg(args, 0), Arg(args, 1), 0, 0 }, result), result, 0);
                return;
            case "C":
                Reply(Locked() ?? Run(new uint[] { 51, Arg(args, 0), Arg(args, 1), Arg(args, 2), 0 }, result), result, 0);
                return;
            case "E":
                Reply(Locked() ?? Run(new uint[] { 52, Arg(args, 0), Arg(args, 1), 0, 0 }, result), result, 0);
                return;
            case "I":
                Reply(Run(new uint[] { 53, Arg(args, 0), Arg(args, 1), 0, 0 }, result), result, 2);
                return;
            case "J":
                Reply(Run(new uint[] { 54, 0, 0, 0, 0 }, result), result, 1);
                return;
            case "K":
                // minor, then major
                Send("0\r\n" + (bootVersion & 0xFF) + "\r\n" + (bootVersion >> 8) + "\r\n");
                return;
            case "M":
                Reply(Run(new uint[] { 56, Arg(args, 0), Arg(args, 1), Arg(args, 2), 0 }, result), result, 1);
                return;
            case "N":
                Reply(Run(new uint[] { 58, 0, 0, 0, 0 }, result), result, 4);
                return;
            case "S":
            {
                uint crc = 0xFFFFFFFF;
                for(uint i = 0; i < Arg(args, 1); i++)
                {
                    crc ^= sysbus.ReadByte(Arg(args, 0) + i, this);
                    for(var bit = 0; bit < 8; bit++)
                    {
                        crc = (crc & 1) != 0 ? (crc >> 1) ^ 0xEDB88320 : crc >> 1;
                    }
                }
                Send("0\r\n" + (~crc) + "\r\n");
                return;
            }
            case "G":
            {
                var locked = Locked();
                if(locked != null)
                {
                    Send(locked + "\r\n");
                    return;
                }
                Send("0\r\n");
                var address = Arg(args, 0);
                LeaveIsp();
                this.Log(LogLevel.Info, "ISP: go to 0x{0:X}", address);
                cpu.PC = address & ~1u;
                ((IHaltable)cpu).IsHalted = false;
                return;
            }
            default:
                Send("1\r\n");   // INVALID_COMMAND
                return;
            }
        }

        private static uint Arg(uint[] args, int index) => index < args.Length ? args[index] : 0;

        private uint? Locked() => unlocked ? (uint?)null : 15;   // CMD_LOCKED

        private void Reply(uint status, uint[] result, int extra)
        {
            var text = status + "\r\n";
            // the result words of a successful command (or a blank check / compare failure)
            if(status == Success || status == SectorNotBlank || status == CompareError)
            {
                var count = status == Success ? (extra == 2 ? 0 : extra) : (status == SectorNotBlank ? 2 : 1);
                for(var i = 1; i <= count; i++)
                {
                    text += result[i] + "\r\n";
                }
            }
            Send(text);
        }

        public uint ReadDoubleWord(long offset) => 0;

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == 0)
            {
                commandTable = value;
            }
            else if(offset == 4)
            {
                Execute(commandTable, value);
            }
        }

        public long Size => 0x10;

        /// <summary>The address the stub stores to: set it to where this peripheral is mapped.</summary>
        public uint PortAddress { get; set; } = 0x1FFF8000;

        private void WriteStub()
        {
            // at 0x1FF0 (the entry, 0x1FFF1FF1 with the Thumb bit): b 0x1F00
            // at 0x1F00: ldr r2, [pc, #8]; str r0, [r2]; str r1, [r2, #4]; bx lr; .word port
            var stub = new ushort[] { 0x4A02, 0x6010, 0x6051, 0x4770, 0x0000, 0x0000 };
            for(var i = 0; i < stub.Length; i++)
            {
                rom.WriteWord(0x1F00 + 2 * i, stub[i]);
            }
            rom.WriteDoubleWord(0x1F0C, PortAddress);
            rom.WriteWord(0x1FF0, 0xE786);
            // at 0x1F20: b . (where the core waits while the ROM runs ISP)
            rom.WriteWord(IspLoopOffset, 0xE7FE);
        }

        private const uint IspLoopOffset = 0x1F20;

        private uint Read(uint address) => sysbus.ReadDoubleWord(address, this);

        private void Write(uint address, uint value) => sysbus.WriteDoubleWord(address, value, this);

        private int Sectors => (int)(flash.Size / sectorSize);

        private void Execute(uint commandAddress, uint resultAddress)
        {
            var command = new uint[5];
            for(var i = 0; i < 5; i++)
            {
                command[i] = Read(commandAddress + (uint)(4 * i));
            }
            var result = new uint[5];
            result[0] = Run(command, result);
            this.Log(LogLevel.Debug, "IAP {0} ({1:X}, {2:X}, {3:X}) -> {4}", command[0], command[1], command[2], command[3], result[0]);
            for(var i = 0; i < 5; i++)
            {
                Write(resultAddress + (uint)(4 * i), result[i]);
            }
        }

        private uint Run(uint[] command, uint[] result)
        {
            switch(command[0])
            {
            case 50: // prepare sectors
                if(!ValidSectors(command[1], command[2]))
                {
                    return InvalidSector;
                }
                preparedFirst = (int)command[1];
                preparedLast = (int)command[2];
                return Success;
            case 51: // copy RAM to flash: destination, source, count
            {
                var destination = command[1];
                var source = command[2];
                var count = command[3];
                if(destination % pageSize != 0 || destination + count > flash.Size)
                {
                    return DestinationAddressError;
                }
                if(source % 4 != 0 || source < SramBase || source + count > SramBase + sram.Size)
                {
                    return SourceAddressError;
                }
                if(count != 64 && count != 128 && count != 256 && count != 512 && count != 1024)
                {
                    return CountError;
                }
                if(!Prepared(destination, destination + count - 1))
                {
                    return SectorNotPrepared;
                }
                for(uint offset = 0; offset < count; offset += 4)
                {
                    // programming clears bits only
                    var value = Read(source + offset);
                    flash.WriteDoubleWord(destination + offset, flash.ReadDoubleWord(destination + offset) & value);
                }
                Unprepare();
                return Success;
            }
            case 52: // erase sectors
                if(!ValidSectors(command[1], command[2]))
                {
                    return InvalidSector;
                }
                if(!Prepared(command[1] * (uint)sectorSize, (command[2] + 1) * (uint)sectorSize - 1))
                {
                    return SectorNotPrepared;
                }
                Erase(command[1] * (uint)sectorSize, (command[2] - command[1] + 1) * (uint)sectorSize);
                Unprepare();
                return Success;
            case 53: // blank check sectors
                if(!ValidSectors(command[1], command[2]))
                {
                    return InvalidSector;
                }
                for(var address = command[1] * (uint)sectorSize; address < (command[2] + 1) * (uint)sectorSize; address += 4)
                {
                    var value = flash.ReadDoubleWord(address);
                    if(value != 0xFFFFFFFF)
                    {
                        result[1] = address;
                        result[2] = value;
                        return SectorNotBlank;
                    }
                }
                return Success;
            case 54:
                result[1] = partId;
                return Success;
            case 55:
                result[1] = bootVersion;
                return Success;
            case 56: // compare: destination, source, count
            {
                var count = command[3];
                if(count % 4 != 0)
                {
                    return CountError;
                }
                for(uint offset = 0; offset < count; offset += 4)
                {
                    if(Read(command[1] + offset) != Read(command[2] + offset))
                    {
                        result[1] = offset;
                        return CompareError;
                    }
                }
                return Success;
            }
            case 57:
                // the ROM does not return: the core halts here and USART0 speaks ISP
                EnterIsp();
                return Success;
            case 58:
                result[1] = 0x12345678;
                result[2] = 0x9ABCDEF0;
                result[3] = 0x0FEDCBA9;
                result[4] = 0x87654321;
                return Success;
            case 59: // erase pages
            {
                var first = command[1] * (uint)pageSize;
                var last = (command[2] + 1) * (uint)pageSize - 1;
                if(command[2] < command[1] || last >= flash.Size)
                {
                    return InvalidSector;
                }
                if(!Prepared(first, last))
                {
                    return SectorNotPrepared;
                }
                Erase(first, last - first + 1);
                Unprepare();
                return Success;
            }
            case 70:
                result[1] = flashController?.Signature(0, flash.Size / 4 - 1) ?? 0;
                return Success;
            default:
                this.Log(LogLevel.Warning, "Unknown IAP command {0}", command[0]);
                return InvalidCommand;
            }
        }

        private bool ValidSectors(uint first, uint last) => first <= last && last < Sectors;

        private bool Prepared(uint firstAddress, uint lastAddress)
        {
            return preparedFirst >= 0 && firstAddress / sectorSize >= preparedFirst && lastAddress / sectorSize <= preparedLast;
        }

        private void Unprepare()
        {
            // a successful write or erase locks the sectors again
            preparedFirst = preparedLast = -1;
        }

        private void Erase(uint address, uint length)
        {
            for(uint offset = 0; offset < length; offset += 4)
            {
                flash.WriteDoubleWord(address + offset, 0xFFFFFFFF);
            }
        }

        private enum IspState
        {
            Off,
            AutoBaud,
            Synchronizing,
            Clock,
            Command,
            WriteData,
        }

        private IspState ispState;
        private bool echo = true;
        private bool unlocked;
        private ulong writeAddress;
        private uint writeRemaining;
        private readonly System.Text.StringBuilder line = new System.Text.StringBuilder();
        private readonly UART.LPC8xx_USART usart;
        private readonly ICPU cpu;
        private readonly GPIOPort.LPC8xx_GPIO gpio;
        private readonly int ispPin;

        private uint commandTable;
        private int preparedFirst = -1;
        private int preparedLast = -1;

        private readonly IMachine machine;
        private readonly IBusController sysbus;
        private readonly MappedMemory rom;
        private readonly MappedMemory flash;
        private readonly MappedMemory sram;
        private readonly Miscellaneous.LPC8xx_FlashController flashController;
        private readonly uint partId;
        private readonly uint bootVersion;
        private readonly int sectorSize;
        private readonly int pageSize;

        private const uint SramBase = 0x10000000;
        private const uint Success = 0;
        private const uint InvalidCommand = 1;
        private const uint SourceAddressError = 2;
        private const uint DestinationAddressError = 3;
        private const uint CountError = 6;
        private const uint InvalidSector = 7;
        private const uint SectorNotBlank = 8;
        private const uint SectorNotPrepared = 9;
        private const uint CompareError = 10;
    }
}
