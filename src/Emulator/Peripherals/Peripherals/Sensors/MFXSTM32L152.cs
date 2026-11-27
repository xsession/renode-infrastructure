//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// The "MFX" multi-function expander of ST Discovery boards (an STM32L152 running ST's MFX firmware, I2C address
    /// 0x42 = 0x84 8-bit; register map of the BSP driver mfxstm32l152): ID (0x7B), SYS_CTRL (GPIO/TS/IDD enables,
    /// software reset), 24 I/Os (GPIO0-15, AGPIO0-7: DIR, TYPE, PUPD, GPO_SET/GPO_CLR, GPIO_STATE), GPI interrupts
    /// (SRC, EVT edge/level, TYPE, PENDING, ACK), the global IRQ_SRC_EN/IRQ_PENDING/IRQ_ACK with the IRQ output
    /// (polarity from MFX_IRQ_OUT) and the IDD current measurement: IDD_CTRL.REQ starts it; after
    /// <see cref="IddMeasurementMs"/> IDD_VALUE holds <see cref="CurrentNanoAmps"/> / 10 and the IDD interrupt is
    /// raised. Outputs 0-23 follow the I/O levels (connect LEDs: <c>4 -> led1@0</c>); <see cref="SetInput"/> drives
    /// the inputs; output 24 is the interrupt line (to the MCU's MFX_IRQ pin).
    /// </summary>
    public class MFXSTM32L152 : II2CPeripheral, INumberedGPIOOutput, IGPIOReceiver
    {
        public MFXSTM32L152(IMachine machine, byte id = 0x7B)
        {
            this.machine = machine;
            this.id = id;
            var conns = new Dictionary<int, IGPIO>();
            for(var i = 0; i < IoCount; i++)
            {
                conns[i] = new GPIO();
            }
            conns[IoCount] = new GPIO();
            Connections = conns;
            Reset();
        }

        public void Reset()
        {
            token++;
            Array.Clear(regs, 0, regs.Length);
            regs[RegId] = id;
            regs[0x01] = 0x01; // firmware version 1.x
            inputs = 0;
            outputs = 0;
            pointer = 0;
            Update();
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            // the first byte of a transaction is the register address; a write may come in several chunks
            var first = 0;
            if(!addressSet)
            {
                pointer = data[0];
                addressSet = true;
                first = 1;
            }
            for(var i = first; i < data.Length; i++)
            {
                WriteRegister(pointer, data[i]);
                pointer = (byte)(pointer + 1);
            }
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = ReadRegister(pointer);
                pointer = (byte)(pointer + 1);
            }
            return result;
        }

        public void FinishTransmission()
        {
            addressSet = false;
        }

        /// <summary>Drive input I/O <paramref name="io"/> (0-15 GPIO, 16-23 AGPIO).</summary>
        public void SetInput(int io, bool level)
        {
            var mask = 1u << io;
            var old = (inputs & mask) != 0;
            inputs = level ? inputs | mask : inputs & ~mask;
            if(old != level)
            {
                InputChanged(io, level);
            }
        }

        public void OnGPIO(int number, bool value) => SetInput(number, value);

        /// <summary>Level of I/O <paramref name="io"/> as the expander sees it.</summary>
        public bool Level(int io) => (State() & (1u << io)) != 0;

        public double CurrentNanoAmps { get; set; } = 1_000_000; // 1 mA

        public int IddMeasurementMs { get; set; } = 50;

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        private uint Reg24(int baseAddress) => regs[baseAddress] | ((uint)regs[baseAddress + 1] << 8) | ((uint)regs[baseAddress + 2] << 16);

        private void SetReg24(int baseAddress, uint value)
        {
            regs[baseAddress] = (byte)value;
            regs[baseAddress + 1] = (byte)(value >> 8);
            regs[baseAddress + 2] = (byte)(value >> 16);
        }

        private uint State()
        {
            var dir = Reg24(RegGpioDir);
            return (outputs & dir) | (inputs & ~dir);
        }

        private byte ReadRegister(byte address)
        {
            if(address >= RegGpioState && address < RegGpioState + 3)
            {
                return (byte)(State() >> (8 * (address - RegGpioState)));
            }
            return regs[address];
        }

        private void WriteRegister(byte address, byte value)
        {
            switch(address)
            {
            case RegSysCtrl:
                if((value & 0x80) != 0)
                {
                    Reset(); // SWRST
                    return;
                }
                regs[address] = value;
                return;
            case RegIrqAck:
                regs[RegIrqPending] &= (byte)~value;
                Update();
                return;
            case RegIddCtrl:
                regs[address] = (byte)(value & ~1);
                if((value & 1) != 0)
                {
                    StartIdd();
                }
                return;
            }
            if(address >= RegGpoSet && address < RegGpoSet + 3)
            {
                outputs |= (uint)value << (8 * (address - RegGpoSet));
                Update();
                return;
            }
            if(address >= RegGpoClr && address < RegGpoClr + 3)
            {
                outputs &= ~((uint)value << (8 * (address - RegGpoClr)));
                Update();
                return;
            }
            if(address >= RegGpiAck && address < RegGpiAck + 3)
            {
                regs[RegGpiPending + address - RegGpiAck] &= (byte)~value;
                if(Reg24(RegGpiPending) == 0)
                {
                    regs[RegIrqPending] &= unchecked((byte)~IrqGpio);
                }
                Update();
                return;
            }
            regs[address] = value;
            Update();
        }

        private void InputChanged(int io, bool level)
        {
            var mask = 1u << io;
            if((Reg24(RegGpiSrc) & mask) != 0)
            {
                var risingOrHigh = (Reg24(RegGpiType) & mask) != 0;
                if(level == risingOrHigh)
                {
                    SetReg24(RegGpiPending, Reg24(RegGpiPending) | mask);
                    regs[RegIrqPending] |= IrqGpio;
                }
            }
            Update();
        }

        private void StartIdd()
        {
            var t = ++token;
            machine.ScheduleAction(TimeInterval.FromMilliseconds((ulong)IddMeasurementMs), _ =>
            {
                if(t != token)
                {
                    return;
                }
                var value = (uint)Math.Max(0, CurrentNanoAmps / 10);
                regs[RegIddValue] = (byte)(value >> 16);
                regs[RegIddValue + 1] = (byte)(value >> 8);
                regs[RegIddValue + 2] = (byte)value;
                regs[RegIrqPending] |= IrqIdd;
                this.Log(LogLevel.Debug, "IDD measurement done: {0} nA", CurrentNanoAmps);
                Update();
            });
        }

        private void Update()
        {
            var state = State();
            for(var i = 0; i < IoCount; i++)
            {
                Connections[i].Set((state & (1u << i)) != 0);
            }
            var active = (regs[RegIrqPending] & regs[RegIrqSrcEn]) != 0;
            var activeHigh = (regs[RegIrqOut] & 0x02) != 0;
            Connections[IoCount].Set(active == activeHigh);
        }

        private const int IoCount = 24;
        private const byte RegId = 0x00, RegIrqPending = 0x08, RegGpiPending = 0x0C, RegGpioState = 0x10,
            RegIddValue = 0x14, RegSysCtrl = 0x40, RegIrqOut = 0x41, RegIrqSrcEn = 0x42, RegIrqAck = 0x44,
            RegGpiSrc = 0x48, RegGpiType = 0x50, RegGpiAck = 0x54, RegGpioDir = 0x60, RegGpoSet = 0x6C,
            RegGpoClr = 0x70, RegIddCtrl = 0x80;
        private const byte IrqGpio = 0x01, IrqIdd = 0x02;

        private readonly IMachine machine;
        private readonly byte id;
        private readonly byte[] regs = new byte[256];
        private uint outputs;
        private uint inputs;
        private byte pointer;
        private bool addressSet;
        private int token;
    }
}
