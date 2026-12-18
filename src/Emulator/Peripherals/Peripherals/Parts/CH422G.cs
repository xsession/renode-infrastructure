//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// WCH CH422G I/O expander (used on Waveshare ESP32-S3 touch LCD boards): 8 bidirectional pins IO0-IO7 switched
    /// together and 4 outputs OC0-OC3, on an I2C-like bus where every command has its own fixed address and carries one
    /// data byte (no register byte). From Espressif's esp_io_expander_ch422g driver and ESPHome's ch422g component (the
    /// WCH data sheet could not be opened while writing this model):
    /// <list type="bullet">
    /// <item>0x24 (8-bit 0x48) system parameters: bit 0 IO_OE = IO0-7 are outputs (all together), bit 2 OD_EN = OC0-3
    /// are open drain (else push-pull); other bits (A_SCAN, SLEEP ...) are stored, not modelled.</item>
    /// <item>0x38 (0x70) write IO0-7 (bit n = IOn); 0x23 (0x46) write OC0-3 (bits 3:0); 0x26 (0x4D) read IO0-7.</item>
    /// </list>
    /// Renode registers a device at one address, so this class sits at 0x24 and <see cref="CH422GCommand"/> objects at
    /// 0x38, 0x23 and 0x26 forward to it (<c>chip</c>, <c>command</c> "io" / "oc" / "read"). Such a chip occupies
    /// 0x23, 0x24, 0x26 and 0x38 (and its other command addresses), so no PCF8574/MCP23017 can share those.
    /// Assumed (no source here): power-on IO_OE = 0 (inputs) and OD_EN = 0, all output latches 1; the IO pins have no
    /// pull-ups (<see cref="ExpanderPins.FloatingLevel"/>); reading 0x26 with IO_OE = 1 returns the pin levels (= the
    /// latch, ESPHome switches IO_OE off around its reads for that reason).
    /// GPIOs: <see cref="ExpanderPins"/> 0-7 = IO0-7, 8-11 = OC0-3.
    /// </summary>
    public class CH422G : ExpanderPins, II2CPeripheral
    {
        public CH422G(IMachine machine) : base(machine, 12, 0)
        {
            Reset();
        }

        public int SystemParameters { get; private set; }

        public int IoLatch { get; private set; }

        public int OcLatch { get; private set; }

        public bool IoOutputs => (SystemParameters & 1) != 0;

        public bool OcOpenDrain => (SystemParameters & 4) != 0;

        public override void Reset()
        {
            SystemParameters = 0;
            IoLatch = 0xFF;
            OcLatch = 0x0F;
            ResetPins();
        }

        /// <summary>A write to the system-parameter address 0x24.</summary>
        public void Write(byte[] data)
        {
            if(data.Length > 0)
            {
                SystemParameters = data[data.Length - 1];
                UpdatePins();
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = (byte)SystemParameters;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        internal void WriteIo(byte value)
        {
            IoLatch = value;
            UpdatePins();
        }

        internal void WriteOc(byte value)
        {
            OcLatch = value & 0x0F;
            UpdatePins();
        }

        internal byte ReadIo() => (byte)(Levels & 0xFF);

        protected override int Drive(int pin)
        {
            if(pin < 8)
            {
                return IoOutputs ? ((IoLatch >> pin & 1) != 0 ? 1 : -1) : 0;
            }
            var high = (OcLatch >> (pin - 8) & 1) != 0;
            return high ? (OcOpenDrain ? 0 : 1) : -1;
        }
    }

    /// <summary>One of the CH422G's command addresses other than 0x24: "io" (0x38, write IO0-7), "oc" (0x23, write
    /// OC0-3), "read" (0x26, read IO0-7). See <see cref="CH422G"/>.</summary>
    public class CH422GCommand : II2CPeripheral
    {
        public CH422GCommand(CH422G chip, string command)
        {
            this.chip = chip;
            this.command = command.ToLowerInvariant();
            if(this.command != "io" && this.command != "oc" && this.command != "read")
            {
                throw new Exceptions.ConstructionException($"unknown command {command}: io, oc or read");
            }
        }

        public void Reset()
        {
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            var v = data[data.Length - 1];
            if(command == "io")
            {
                chip.WriteIo(v);
            }
            else if(command == "oc")
            {
                chip.WriteOc(v);
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = command == "read" ? chip.ReadIo() : (byte)0xFF;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private readonly CH422G chip;
        private readonly string command;
    }
}
