//
// Copyright (c) 2026 embeddyn contributors (from DS18B20.cs)
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Maxim (Analog Devices) MAX31850K cold-junction-compensated thermocouple-to-digital converter on 1-Wire (K type), its bus
    /// timing and ROM commands as in <see cref="DS18B20"/> (READ ROM 33, MATCH ROM 55, SKIP ROM CC, SEARCH ROM F0, ALARM SEARCH
    /// EC). Family code 0x3B (DallasTemperature: "DS1825MODEL 0x3B, also MAX31850"; MAX31850EVKIT document).
    /// Function commands: CONVERT T 44 (72 ms typical, 100 ms at most: OneWireNg; read slots return 0 until done),
    /// READ SCRATCHPAD BE, READ POWER SUPPLY B4. Scratchpad (OneWireNg, RobTillaart MAX31850, DallasTemperature):
    /// <list type="bullet">
    /// <item>bytes 0-1: thermocouple temperature, 14 bits signed in bits 15..2, 0.25 °C; bit 0 fault.</item>
    /// <item>bytes 2-3: internal (cold-junction) temperature, 12 bits signed in bits 15..4, 0.0625 °C; byte 2 bit 0 open
    /// circuit, bit 1 short to GND, bit 2 short to VDD.</item>
    /// <item>byte 4 configuration: bits 3..0 the AD3..AD0 pins (<see cref="Address"/>), bit 7 set (DallasTemperature tells
    /// a MAX31850 from a DS1825 by it); bytes 5-7 reserved, read all ones (data sheet excerpt); byte 8 CRC-8 of 0-7.</item>
    /// </list>
    /// Not found in the sources opened: bits 6..4 of the configuration (1 here), the scratchpad before the first conversion
    /// (0 °C here), and how the part answers WRITE SCRATCHPAD, COPY and RECALL (ignored here, as the MAX31850 has no alarm
    /// registers or EEPROM per the libraries' command lists). A fault sets the thermocouple value to the last good one
    /// (not stated; the libraries only read the flags then).
    /// </summary>
    public class MAX31850 : IGPIOReceiver
    {
        public MAX31850(IMachine machine, ulong serial = 0x0000_0031_8500UL, byte family = 0x3B, int address = 0)
        {
            this.machine = machine;
            Data = new GPIO();
            rom = new byte[8];
            rom[0] = family;
            for(var i = 0; i < 6; i++)
            {
                rom[1 + i] = (byte)(serial >> (8 * i));
            }
            rom[7] = Crc8(rom, 7);
            Serial = serial;
            Address = address & 0x0F;
            Reset();
        }

        public GPIO Data { get; }

        public ulong Serial { get; }

        public int Address { get; }

        /// <summary>The hot junction, °C (K type: -270 to 1372).</summary>
        public double Temperature { get; set; } = 21.5;

        /// <summary>The cold junction (the package), °C.</summary>
        public double ColdJunction { get; set; } = 25;

        public bool OpenCircuit { get; set; }
        public bool ShortToGround { get; set; }
        public bool ShortToVdd { get; set; }

        public string Rom => BitConverter.ToString(rom).Replace("-", "");

        public void Reset()
        {
            scratch = new byte[] { 0, 0, 0, 0, (byte)(0xF0 | Address), 0xFF, 0xFF, 0xFF, 0 };
            scratch[8] = Crc8(scratch, 8);
            Data.Set(true);
            state = State.Idle;
            converting = false;
            lowSince = -1;
            releaseGeneration++;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            var now = PartTime.Now(machine);
            if(!value)
            {
                lowSince = now;
                readSlot = sending;
                if(sending)
                {
                    SlotStart();
                }
                return;
            }
            if(lowSince < 0)
            {
                return;
            }
            var low = now - lowSince;
            lowSince = -1;
            if(low >= 400e-6)
            {
                BusReset();
                return;
            }
            if(readSlot)
            {
                readSlot = false;   // the end of a read slot, not a written bit
                return;
            }
            if(!sending && state != State.Idle)
            {
                ReceiveBit(low < 15e-6 ? 1 : 0);
            }
        }

        private enum State { Idle, RomCommand, MatchRom, Search, Function, Done }

        private void BusReset()
        {
            sending = false;
            outBits.Clear();
            inBits = 0;
            inCount = 0;
            state = State.RomCommand;
            // presence pulse
            PartTime.After(machine, 30e-6, () =>
            {
                Data.Set(false);
                PartTime.After(machine, 120e-6, () => Data.Set(true));
            });
        }

        // the host started a read slot: put our bit on the line
        private void SlotStart()
        {
            int bit;
            if(outBits.Count > 0)
            {
                bit = outBits.Dequeue();
            }
            else if(state == State.Function && converting)
            {
                bit = 0;    // busy
            }
            else
            {
                bit = 1;
            }
            if(state == State.Search && outBits.Count == 0)
            {
                sending = false;    // after id bit and complement the host writes the direction bit
            }
            else if(outBits.Count == 0 && !(state == State.Function && pollStatus))
            {
                sending = false;
            }
            if(bit == 0)
            {
                Data.Set(false);
                var g = ++releaseGeneration;
                PartTime.After(machine, 45e-6, () =>
                {
                    if(g == releaseGeneration)
                    {
                        Data.Set(true);
                    }
                });
            }
        }

        private void Send(byte[] bytes)
        {
            foreach(var b in bytes)
            {
                for(var i = 0; i < 8; i++)
                {
                    outBits.Enqueue((b >> i) & 1);
                }
            }
            sending = true;
        }

        private void ReceiveBit(int bit)
        {
            if(state == State.Search)
            {
                var mine = (rom[searchBit / 8] >> (searchBit % 8)) & 1;
                if(bit != mine)
                {
                    state = State.Idle;     // another device continues
                    return;
                }
                searchBit++;
                if(searchBit == 64)
                {
                    state = State.Function;
                    return;
                }
                SearchNext();
                return;
            }
            inBits |= bit << inCount;
            inCount++;
            if(inCount < 8)
            {
                return;
            }
            var b = (byte)inBits;
            inBits = 0;
            inCount = 0;
            ReceiveByte(b);
        }

        private void SearchNext()
        {
            var mine = (rom[searchBit / 8] >> (searchBit % 8)) & 1;
            outBits.Enqueue(mine);
            outBits.Enqueue(mine ^ 1);
            sending = true;
        }

        private void ReceiveByte(byte b)
        {
            switch(state)
            {
            case State.RomCommand:
                switch(b)
                {
                case 0x33: Send(rom); state = State.Function; break;
                case 0x55: state = State.MatchRom; matchIndex = 0; break;
                case 0xCC: state = State.Function; break;
                case 0xF0:
                case 0xEC:
                    if(b == 0xEC && !Alarm())
                    {
                        state = State.Idle;
                        break;
                    }
                    state = State.Search;
                    searchBit = 0;
                    SearchNext();
                    break;
                default:
                    this.Log(LogLevel.Debug, "unknown ROM command 0x{0:X2}", b);
                    state = State.Idle;
                    break;
                }
                break;
            case State.MatchRom:
                if(b != rom[matchIndex])
                {
                    state = State.Idle;
                    break;
                }
                if(++matchIndex == 8)
                {
                    state = State.Function;
                }
                break;
            case State.Function:
                Function(b);
                break;
            default:
                break;
            }
        }

        private void Function(byte b)
        {
            pollStatus = false;
            switch(b)
            {
            case 0x44:
            {
                converting = true;
                pollStatus = true;
                sending = true;     // read slots now report the conversion status
                PartTime.After(machine, ConversionTime, () =>
                {
                    StoreTemperature();
                    converting = false;
                });
                break;
            }
            case 0xBE: Send(scratch); break;
            case 0xB4:
                outBits.Enqueue(1);     // externally powered
                sending = true;
                break;
            default:
                this.Log(LogLevel.Debug, "unknown function command 0x{0:X2}", b);
                state = State.Idle;
                break;
            }
        }

        private void StoreTemperature()
        {
            var fault = OpenCircuit || ShortToGround || ShortToVdd;
            var hot = fault ? (short)(scratch[0] | scratch[1] << 8) & ~3 : (int)Math.Round(Math.Max(-2048, Math.Min(2047.75, Temperature)) * 4) << 2;
            var cold = (int)Math.Round(Math.Max(-128, Math.Min(127.9375, ColdJunction)) * 16) << 4;
            hot |= fault ? 1 : 0;
            cold |= (OpenCircuit ? 1 : 0) | (ShortToGround ? 2 : 0) | (ShortToVdd ? 4 : 0);
            scratch[0] = (byte)hot;
            scratch[1] = (byte)(hot >> 8);
            scratch[2] = (byte)cold;
            scratch[3] = (byte)(cold >> 8);
            scratch[8] = Crc8(scratch, 8);
        }

        private bool Alarm() => false;                  // no alarm registers

        private static byte Crc8(byte[] data, int length)
        {
            byte crc = 0;
            for(var i = 0; i < length; i++)
            {
                var b = data[i];
                for(var j = 0; j < 8; j++)
                {
                    var mix = (byte)((crc ^ b) & 1);
                    crc >>= 1;
                    if(mix != 0)
                    {
                        crc ^= 0x8C;
                    }
                    b >>= 1;
                }
            }
            return crc;
        }

        private readonly IMachine machine;
        private readonly byte[] rom;
        private readonly Queue<int> outBits = new Queue<int>();
        private byte[] scratch;
        private State state;
        private bool sending, converting, pollStatus, readSlot;
        private double lowSince;
        private int inBits, inCount, matchIndex, searchBit, releaseGeneration;

        private const double ConversionTime = 0.072;
    }
}
