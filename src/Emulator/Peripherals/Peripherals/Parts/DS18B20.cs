//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// DS18B20 1-Wire temperature sensor (externally powered). Input 0 is the bus as the host drives it (on an
    /// AVR port: output 8+n, low while the MCU pulls the pin low); <see cref="Data"/> goes to the pin's input
    /// and pulls the bus low when the sensor answers. Timing follows the datasheet and the OneWire library:
    /// a low pulse of at least 480 µs is a reset (presence pulse: 15-60 µs after the release, 60-240 µs long);
    /// shorter ones are time slots, a write-1 when the host releases within 15 µs and a write-0 otherwise; in
    /// a read slot the sensor holds the line low for 45 µs from the falling edge to send a 0.
    /// ROM commands: READ ROM 33, MATCH ROM 55, SKIP ROM CC, SEARCH ROM F0, ALARM SEARCH EC. Function commands:
    /// CONVERT T 44 (750/375/188/94 ms by resolution; read slots return 0 until done), READ SCRATCHPAD BE,
    /// WRITE SCRATCHPAD 4E, COPY SCRATCHPAD 48, RECALL E2 B8, READ POWER SUPPLY B4. ROM: family 0x28, the
    /// 48-bit <see cref="Serial"/>, CRC8. Until the first conversion the temperature register reads 85 °C.
    /// </summary>
    public class DS18B20 : IGPIOReceiver
    {
        public DS18B20(IMachine machine, ulong serial = 0x0000_0123_4567UL, byte family = 0x28)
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
            eeprom = new byte[] { 0x4B, 0x46, 0x7F };   // TH, TL, configuration (12-bit) as shipped
            Reset();
        }

        public GPIO Data { get; }

        public ulong Serial { get; }

        public double Temperature { get; set; } = 21.5;

        public string Rom => BitConverter.ToString(rom).Replace("-", "");

        public void Reset()
        {
            scratch = new byte[] { 0x50, 0x05, eeprom[0], eeprom[1], eeprom[2], 0xFF, 0x0C, 0x10, 0 };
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

        private enum State { Idle, RomCommand, MatchRom, Search, Function, WriteScratch, Done }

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
            case State.WriteScratch:
                scratch[2 + writeIndex] = b;
                if(++writeIndex == 3)
                {
                    scratch[4] = (byte)((scratch[4] & 0x60) | 0x1F);
                    scratch[8] = Crc8(scratch, 8);
                    state = State.Done;
                }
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
                var res = (scratch[4] >> 5) & 3;
                var seconds = 0.09375 * (1 << res);
                PartTime.After(machine, seconds, () =>
                {
                    StoreTemperature();
                    converting = false;
                });
                break;
            }
            case 0xBE: Send(scratch); break;
            case 0x4E: state = State.WriteScratch; writeIndex = 0; break;
            case 0x48:
                eeprom[0] = scratch[2];
                eeprom[1] = scratch[3];
                eeprom[2] = scratch[4];
                state = State.Done;
                break;
            case 0xB8:
                scratch[2] = eeprom[0];
                scratch[3] = eeprom[1];
                scratch[4] = eeprom[2];
                scratch[8] = Crc8(scratch, 8);
                sending = true;     // reports 1 (done)
                break;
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
            var res = (scratch[4] >> 5) & 3;
            var raw = (int)Math.Round(Math.Max(-55, Math.Min(125, Temperature)) * 16);
            raw &= ~((1 << (3 - res)) - 1);     // undefined low bits at lower resolutions read 0
            scratch[0] = (byte)raw;
            scratch[1] = (byte)(raw >> 8);
            scratch[8] = Crc8(scratch, 8);
        }

        private bool Alarm()
        {
            var t = (short)(scratch[0] | (scratch[1] << 8)) / 16.0;
            return t >= (sbyte)scratch[2] || t <= (sbyte)scratch[3];
        }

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
        private readonly byte[] eeprom;
        private readonly Queue<int> outBits = new Queue<int>();
        private byte[] scratch;
        private State state;
        private bool sending, converting, pollStatus, readSlot;
        private double lowSince;
        private int inBits, inCount, matchIndex, searchBit, writeIndex, releaseGeneration;
    }
}
