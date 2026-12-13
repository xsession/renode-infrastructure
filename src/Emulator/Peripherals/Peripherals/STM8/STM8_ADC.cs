//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;

namespace Antmicro.Renode.Peripherals.STM8
{
    /// <summary>
    /// ADC1 at 0x53E0: single, continuous and scan conversions with the data buffer and the analog watchdog. A trigger by TIM1 or the ETR pin
    /// is not modelled. Set the voltages at its inputs with <see cref="SetVoltage"/>.
    /// </summary>
    public class STM8_ADC : IBytePeripheral, IKnownSize, Parts.IAnalogInputs
    {
        public STM8_ADC(IMachine machine, STM8_System system, int interrupt = 22)
        {
            this.system = system;
            this.interrupt = interrupt;
            done = system.Master.NewAlarm("adc", OnDone);
            system.WasReset += OnReset;
            OnReset();
        }

        public long Size => 0x30;

        /// <summary>VDDA in volts: full scale.</summary>
        public double Supply { get; set; } = 5.0;

        public void SetVoltage(int channel, double volts)
        {
            if(channel >= 0 && channel < voltages.Length)
            {
                voltages[channel] = volts;
            }
        }

        public double GetVoltage(int channel) => channel >= 0 && channel < voltages.Length ? voltages[channel] : 0;

        public byte ReadByte(long offset) => registers[offset];

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case CSR:
                // EOC and AWD by writing 0
                registers[CSR] = (byte)((registers[CSR] & value & 0xC0) | (value & 0x3F));
                Update();
                break;
            case CR1:
            {
                var was = registers[CR1];
                registers[CR1] = value;
                if((value & 1) == 0)
                {
                    done.Cancel();
                }
                else if((was & 1) != 0 && !done.Pending && ((value ^ was) & 0x73) == 0)
                {
                    position = 0;
                    Start();
                }
                break;
            }
            case CR3: registers[CR3] = (byte)((value & 0x80) | (registers[CR3] & value & 0x40)); break;
            default:
                if(offset >= 0x26 && offset < 0x2C)
                {
                    registers[offset] = value;
                }
                else if(offset == CR2 || offset >= 0x2E)
                {
                    registers[offset] = value;
                }
                break;
            }
        }

        public void Reset()
        {
        }

        private bool Scan => (registers[CR2] & 2) != 0;

        private void Start()
        {
            done.In(14 * Dividers[registers[CR1] >> 4 & 7]);
        }

        private void OnDone()
        {
            var last = registers[CSR] & 15;
            var channel = Scan ? position : last;
            var v = (int)Math.Max(0, Math.Min(1023, voltages[channel] / Supply * 1024));
            var buffered = Scan || (registers[CR3] & 0x80) != 0;
            var at = buffered ? 2 * Math.Min(9, position) : 0x24;
            if((registers[CR2] & 8) != 0)
            {
                registers[at] = (byte)(v >> 8);
                registers[at + 1] = (byte)v;
            }
            else
            {
                registers[at] = (byte)(v >> 2);
                registers[at + 1] = (byte)(v & 3);
            }
            if(buffered && !Scan)
            {
                registers[0x24] = registers[at];
                registers[0x25] = registers[at + 1];
            }
            var high = registers[0x28] << 2 | (registers[0x29] & 3);
            var low = registers[0x2A] << 2 | (registers[0x2B] & 3);
            if(v > high || v < low)
            {
                registers[CSR] |= 0x40;
                if(channel < 8)
                {
                    registers[0x2D] |= (byte)(1 << channel);
                }
                else
                {
                    registers[0x2C] |= (byte)(1 << (channel - 8));
                }
            }
            var continuous = (registers[CR1] & 2) != 0;
            var complete = true;
            if(Scan)
            {
                complete = position >= last;
                position = complete ? 0 : position + 1;
            }
            else if(buffered && continuous)
            {
                complete = position >= 9;
                position = complete ? 0 : position + 1;
            }
            if(complete)
            {
                if((registers[CSR] & 0x80) != 0 && buffered)
                {
                    registers[CR3] |= 0x40;         // OVR
                }
                registers[CSR] |= 0x80;
            }
            if(!complete || continuous)
            {
                Start();
            }
            Update();
        }

        private void Update()
        {
            var c = registers[CSR];
            system.SetLine(interrupt, (c & 0xA0) == 0xA0 || (c & 0x50) == 0x50);
        }

        private void OnReset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[0x28] = 0xFF;
            registers[0x29] = 3;
            position = 0;
            done.Cancel();
        }

        private const int CSR = 0x20, CR1 = 0x21, CR2 = 0x22, CR3 = 0x23;
        private static readonly ulong[] Dividers = { 2, 3, 4, 6, 8, 10, 12, 18 };

        private readonly STM8_System system;
        private readonly int interrupt;
        private readonly CycleClock.Alarm done;
        private readonly byte[] registers = new byte[0x30];
        private readonly double[] voltages = new double[16];
        private int position;
    }
}
