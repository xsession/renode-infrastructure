//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Linq;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.SPI
{
    // The Arria 10 SoC development kit's system resource chip (a MAX V CPLD, "altr,a10sr") on HPS SPI1.
    // Linux reaches it through regmap: the first byte is the register address with bit 0 set for a read,
    // the second byte is the data. Registers sit at even addresses 0x00-0x1E. LEDs are bits 7:4 of 0x02,
    // the push buttons and DIP switches are 0x04 (buttons 3:0, switches 7:4) with sticky change flags in 0x06
    // (written 1 to clear), and IRQ (active low on the board, wired to HPS GPIO1 pin 5) follows the flags.
    public class Altera_A10SR : ISPIPeripheral, IGPIOSender
    {
        public Altera_A10SR(byte version = 0x07)
        {
            this.version = version;
            IRQ = new GPIO();
            Reset();
        }

        public void Reset()
        {
            registers = new byte[RegisterCount];
            registers[Version / 2] = version;
            registers[PowerGood1 / 2] = 0xFF;
            registers[PowerGood2 / 2] = 0xFF;
            registers[PowerGood3 / 2] = 0xFF;
            registers[ButtonsAndSwitches / 2] = 0x0F; // buttons read 1 when released
            state = State.Address;
            UpdateInterrupt();
        }

        public byte Transmit(byte data)
        {
            switch(state)
            {
            case State.Address:
                address = (byte)(data & 0xFE);
                isRead = (data & 1) != 0;
                state = State.Data;
                return 0;
            case State.Data:
                state = State.Done;
                if(address / 2 >= RegisterCount)
                {
                    this.Log(LogLevel.Warning, "Access to unknown register 0x{0:X2}", address);
                    return 0;
                }
                if(isRead)
                {
                    return registers[address / 2];
                }
                Write(address, data);
                return 0;
            default:
                return 0;
            }
        }

        public void FinishTransmission()
        {
            state = State.Address;
        }

        // Button n (0-3) pressed or released; a change sets its flag in register 0x06.
        public void SetButton(int button, bool pressed)
        {
            SetInput(button, !pressed);
        }

        // DIP switch n (0-3) on or off.
        public void SetSwitch(int number, bool on)
        {
            SetInput(4 + number, on);
        }

        public byte Leds => (byte)(registers[LedRegister / 2] >> 4);

        public byte Register(byte address) => registers[(address & 0x1E) / 2];

        public GPIO IRQ { get; }

        private void SetInput(int bit, bool level)
        {
            var old = registers[ButtonsAndSwitches / 2];
            var value = level ? (byte)(old | (1 << bit)) : (byte)(old & ~(1 << bit));
            if(value == old)
            {
                return;
            }
            registers[ButtonsAndSwitches / 2] = value;
            registers[InputFlags / 2] |= (byte)(1 << bit);
            UpdateInterrupt();
        }

        private void Write(byte register, byte value)
        {
            switch(register)
            {
            case LedRegister:
                var old = Leds;
                registers[register / 2] = (byte)(value & 0xF0);
                if(old != Leds)
                {
                    this.Log(LogLevel.Info, "LEDs: {0}", string.Join(" ", Enumerable.Range(0, 4).Select(i => ((Leds >> i) & 1) != 0 ? "on" : "off")));
                }
                break;
            case InputFlags:
                registers[register / 2] &= (byte)~value;
                UpdateInterrupt();
                break;
            case Version:
            case ButtonsAndSwitches:
            case PowerGood1:
            case PowerGood2:
            case PowerGood3:
                this.Log(LogLevel.Warning, "Write 0x{0:X2} to read-only register 0x{1:X2}", value, register);
                break;
            case WarmResetKey:
                registers[register / 2] = value;
                break;
            case WarmReset:
                registers[register / 2] = value;
                this.Log(LogLevel.Info, "HPS warm reset register written: 0x{0:X2}", value);
                break;
            default:
                registers[register / 2] = value;
                break;
            }
        }

        private void UpdateInterrupt()
        {
            // the board drives the line low while a flag is set (the device tree uses IRQ_TYPE_LEVEL_LOW)
            IRQ.Set(registers[InputFlags / 2] == 0);
        }

        private byte[] registers;
        private State state;
        private byte address;
        private bool isRead;
        private readonly byte version;

        private const int RegisterCount = 16;
        private const byte Version = 0x00;
        private const byte LedRegister = 0x02;
        private const byte ButtonsAndSwitches = 0x04;
        private const byte InputFlags = 0x06;
        private const byte PowerGood1 = 0x08;
        private const byte PowerGood2 = 0x0A;
        private const byte PowerGood3 = 0x0C;
        private const byte WarmReset = 0x1A;
        private const byte WarmResetKey = 0x1C;

        private enum State
        {
            Address,
            Data,
            Done,
        }
    }
}
