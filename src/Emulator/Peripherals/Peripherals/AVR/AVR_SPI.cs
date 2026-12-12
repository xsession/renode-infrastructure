//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.AVR
{
    /// <summary>
    /// Classic megaAVR SPI master: SPCR (+0), SPSR (+1), SPDR (+2). A byte written to SPDR is exchanged with
    /// the selected slave after 8 SCK periods (SPR1:0, SPI2X), then SPIF is set (cleared by reading SPSR and
    /// then SPDR, or by entering the SPI vector). Slaves are registered at their chip-select pin: address =
    /// 8 * port index + pin (porta = 0, portb = 1, ...; e.g. 10 for portb.2, Arduino D10 on an Uno); a slave is
    /// selected while that pin is low, and raising it ends the transmission. A slave registered at -1 is
    /// always selected. With nothing selected the master reads 0xFF. GPIO output 0: transfer complete.
    /// </summary>
    public class AVR_SPI : AVR_SPIHost, IBytePeripheral, IKnownSize, IAVRInterruptAcknowledge
    {
        public AVR_SPI(IMachine machine, long frequency = 16000000, int vector = -1) : base(machine)
        {
            this.vector = vector;
            clock = new AVR_CycleClock(machine, this, frequency, "sck");
            IRQ = new GPIO();
            Reset();
        }

        public long Size => 3;

        public GPIO IRQ { get; }

        public override void Reset()
        {
            clock.Reset();
            spcr = spsr = spdr = 0;
            busy = false;
            spifRead = false;
            IRQ.Unset();
        }

        public byte ReadByte(long offset)
        {
            switch(offset)
            {
            case 0: return spcr;
            case 1:
                spifRead = (spsr & 0x80) != 0;
                return spsr;
            case 2:
                if(spifRead)
                {
                    spsr &= 0x3F;
                    spifRead = false;
                    Update();
                }
                return spdr;
            default: return 0;
            }
        }

        public void WriteByte(long offset, byte value)
        {
            switch(offset)
            {
            case 0: spcr = value; break;
            case 1: spsr = (byte)((spsr & 0xFE) | (value & 1)); break;
            case 2:
                if(spifRead)
                {
                    spsr &= 0x3F;
                    spifRead = false;
                }
                if(busy)
                {
                    spsr |= 0x40;   // WCOL
                    break;
                }
                if((spcr & 0x40) == 0)
                {
                    break;          // SPE clear
                }
                txByte = value;
                busy = true;
                clock.Schedule(8UL * Divider, OnDone);
                break;
            default: break;
            }
            Update();
        }

        public void InterruptAcknowledged(int v)
        {
            if(vector >= 0 && v == vector)
            {
                spsr &= 0x3F;
                Update();
            }
        }

        private ulong Divider
        {
            get
            {
                var d = new ulong[] { 4, 16, 64, 128 }[spcr & 3];
                return (spsr & 1) != 0 ? d / 2 : d;
            }
        }

        private void OnDone()
        {
            busy = false;
            var slave = Selected();
            spdr = slave != null ? slave.Transmit(txByte) : (byte)0xFF;
            spsr |= 0x80;
            Update();
        }

        private void Update()
        {
            IRQ.Set((spsr & 0x80) != 0 && (spcr & 0x80) != 0);
        }

        private readonly int vector;
        private readonly AVR_CycleClock clock;
        private byte spcr, spsr, spdr, txByte;
        private bool busy, spifRead;
    }

    /// <summary>
    /// SPI slaves registered at their chip-select pin: address = 8 * port index + pin (porta = 0, portb = 1, ...);
    /// a slave is selected while that pin is low, raising it ends the transmission; -1 is always selected.
    /// </summary>
    public abstract class AVR_SPIHost : SimpleContainer<ISPIPeripheral>
    {
        protected AVR_SPIHost(IMachine machine) : base(machine)
        {
        }

        protected ISPIPeripheral Selected()
        {
            Resolve();
            foreach(var kv in ChildCollection)
            {
                if(kv.Key < 0)
                {
                    return kv.Value;
                }
                if(csPorts.TryGetValue(kv.Key, out var cs) && cs.Item1 != null && !cs.Item1.GetPinLevel(cs.Item2))
                {
                    return kv.Value;
                }
            }
            return null;
        }

        private void Resolve()
        {
            foreach(var kv in ChildCollection)
            {
                var address = kv.Key;
                if(address < 0 || csPorts.ContainsKey(address))
                {
                    continue;
                }
                var name = "sysbus.port" + (char)('a' + address / 8);
                if(!machine.TryGetByName(name, out AVR_Port port))
                {
                    this.Log(LogLevel.Error, "chip select {0}: no port {1}", address, name);
                    csPorts[address] = (null, 0);
                    continue;
                }
                var pin = address % 8;
                var slave = kv.Value;
                csPorts[address] = (port, pin);
                port.PinChanged += (p, level) =>
                {
                    if(p == pin && level)
                    {
                        slave.FinishTransmission();
                    }
                };
            }
        }

        private readonly Dictionary<int, (AVR_Port, int)> csPorts = new Dictionary<int, (AVR_Port, int)>();
    }
}
