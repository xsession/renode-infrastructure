//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// X-Powers AXP192 power-management IC (I2C address 0x34; registers auto-increment on multi-byte access).
    /// Rails DCDC1-3, LDO2/3 and EXTEN follow register 0x10/0x12 and their voltage registers (0x23, 0x26-0x28);
    /// GPIO outputs 0..5 = DCDC1, DCDC2, DCDC3, LDO2, LDO3, EXTEN switch the supplied parts on and off, output 6 is
    /// the open-drain IRQ line (low while an enabled IRQ is pending), output 7 the CHGLED (high = lit).
    /// The ADC registers report the battery, VBUS and ACIN voltages and currents, the die temperature and the
    /// APS voltage from <see cref="BatteryVoltage"/>, <see cref="VbusVoltage"/> and the other properties; the
    /// coulomb counters integrate the charge/discharge currents. <see cref="PressPowerKey"/> raises the PEK
    /// short/long press IRQs; VBUS plug/unplug and charging start/stop raise theirs.
    /// </summary>
    public class AXP192 : II2CPeripheral, INumberedGPIOOutput
    {
        public AXP192(IMachine machine)
        {
            this.machine = machine;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 8; i++)
            {
                c[i] = new GPIO();
            }
            Connections = c;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public double BatteryVoltage { get => battery; set { battery = value; Update(); } }
        public bool BatteryPresent { get => batteryPresent; set { batteryPresent = value; Update(); } }
        public double VbusVoltage { get => vbus; set { vbus = value; Update(); } }
        public double VbusCurrent { get; set; } = 0.12;
        public double AcinVoltage { get; set; }
        public double ChargeCurrent { get; set; } = 0.18;
        public double DischargeCurrent { get; set; } = 0.11;
        public double Temperature { get; set; } = 36.5;

        public bool VbusPresent => vbus > 4.0;
        public bool Charging => VbusPresent && batteryPresent && (regs[0x33] & 0x80) != 0 && battery < ChargeTarget - 0.01;

        public double Dcdc1Voltage => 0.7 + 0.025 * (regs[0x26] & 0x7F);
        public double Dcdc3Voltage => 0.7 + 0.025 * (regs[0x27] & 0x7F);
        public double Ldo2Voltage => 1.8 + 0.1 * (regs[0x28] >> 4);
        public double Ldo3Voltage => 1.8 + 0.1 * (regs[0x28] & 0xF);
        public bool Dcdc1On => (regs[0x12] & 0x01) != 0;
        public bool Dcdc3On => (regs[0x12] & 0x02) != 0;
        public bool Ldo2On => (regs[0x12] & 0x04) != 0;
        public bool Ldo3On => (regs[0x12] & 0x08) != 0;
        public bool Dcdc2On => (regs[0x12] & 0x10) != 0;
        public bool ExtenOn => (regs[0x12] & 0x40) != 0;
        public bool PoweredOff { get; private set; }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x03] = 0x03;
            regs[0x10] = 0xFF;
            // T-Beam power-up defaults: DCDC1 3.3 V, DCDC3 3.3 V on, LDO2/LDO3 3.3 V (switched off by default)
            regs[0x12] = 0x4F & ~0x0C;
            regs[0x23] = 0x16;
            regs[0x26] = 0x68;
            regs[0x27] = 0x68;
            regs[0x28] = 0xFF;
            regs[0x30] = 0x60;
            regs[0x31] = 0x03;
            regs[0x32] = 0x46;
            regs[0x33] = 0xC1;
            regs[0x34] = 0x41;
            regs[0x36] = 0x5D;
            regs[0x40] = 0xD8;
            regs[0x41] = 0xFF;
            regs[0x42] = 0x3B;
            regs[0x43] = 0xC1;
            regs[0x82] = 0x83;
            regs[0x84] = 0x32;
            regs[0x90] = 0x07;
            regs[0x92] = 0x07;
            regs[0x93] = 0x07;
            pointer = 0;
            first = true;
            lastVbus = VbusPresent;
            lastCharging = Charging;
            chargeCoulomb = dischargeCoulomb = 0;
            lastUpdate = Now;
            PoweredOff = false;
            Update();
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            var i = 0;
            if(first)
            {
                pointer = data[0];
                first = false;
                i = 1;
            }
            for(; i < data.Length; i++)
            {
                WriteRegister(pointer++, data[i]);
            }
        }

        public byte[] Read(int count = 1)
        {
            Integrate();
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(pointer++);
            }
            return r;
        }

        public void FinishTransmission()
        {
            first = true;
        }

        /// <summary>Presses the PEK (power) key for <paramref name="seconds"/>: short (&lt; 1 s) or long press IRQ.</summary>
        public void PressPowerKey(double seconds = 0.2)
        {
            RaiseIrq(2, seconds >= 1.0 ? 0x01 : 0x02);
        }

        private byte ReadRegister(byte a)
        {
            switch(a)
            {
            case 0x00:
                return (byte)((AcinVoltage > 4 ? 0xC0 : 0) | (VbusPresent ? 0x30 : 0) | (Charging ? 0x04 : 0) | 0x01);
            case 0x01:
                return (byte)((Charging ? 0x40 : 0) | (batteryPresent ? 0x20 : 0));
            }
            if(adc.TryGetValue(a, out var v))
            {
                return v;
            }
            return regs[a];
        }

        private void WriteRegister(byte a, byte v)
        {
            switch(a)
            {
            case 0x00:
            case 0x01:
            case 0x03:
                return;
            case 0x44:
            case 0x45:
            case 0x46:
            case 0x47:
            case 0x4D:
                regs[a] &= (byte)~v;
                UpdateIrq();
                return;
            case 0x32:
                regs[a] = v;
                if((v & 0x80) != 0)
                {
                    PoweredOff = true;
                    regs[0x12] = 0;
                    this.Log(LogLevel.Info, "Shutdown requested: all rails off");
                }
                UpdateRails();
                UpdateLed();
                return;
            case 0xB8:
                regs[a] = (byte)(v & 0xC0);
                if((v & 0x20) != 0)
                {
                    chargeCoulomb = dischargeCoulomb = 0;
                }
                if((v & 0x40) != 0)
                {
                    regs[a] |= 0x40;
                }
                Update();
                return;
            }
            regs[a] = v;
            if(a == 0x10 || a == 0x12)
            {
                UpdateRails();
            }
            else if(a >= 0x40 && a <= 0x43 || a == 0x4A)
            {
                UpdateIrq();
            }
            else if(a == 0x33 || a == 0x82 || a == 0x83)
            {
                Update();
            }
        }

        private void Update()
        {
            Integrate();
            if(VbusPresent != lastVbus)
            {
                RaiseIrq(0, VbusPresent ? 0x08 : 0x04);
                lastVbus = VbusPresent;
            }
            if(Charging != lastCharging)
            {
                RaiseIrq(1, Charging ? 0x08 : 0x04);
                lastCharging = Charging;
            }
            Put12(0x56, AcinVoltage / 0.0017);
            Put12(0x58, 0);
            Put12(0x5A, vbus / 0.0017);
            Put12(0x5C, VbusPresent ? VbusCurrent / 0.000375 : 0);
            Put12(0x5E, (Temperature + 144.7) / 0.1);
            Put12(0x62, 0x800);
            Put12(0x78, batteryPresent ? battery / 0.0011 : 0);
            Put13(0x7A, Charging ? ChargeCurrent / 0.0005 : 0);
            Put13(0x7C, !Charging && batteryPresent && !VbusPresent ? DischargeCurrent / 0.0005 : 0);
            Put12(0x7E, (VbusPresent ? Math.Max(vbus - 0.3, battery) : battery) / 0.0014);
            var power = (uint)Math.Round(battery * (Charging ? ChargeCurrent : DischargeCurrent) / 0.0000011 / 0.5);
            adc[0x70] = (byte)(power >> 16);
            adc[0x71] = (byte)(power >> 8);
            adc[0x72] = (byte)power;
            // coulomb counters: mAh = 65536 * 0.5 mA * count / 3600 / 25 Hz (ADC rate)
            PutCounter(0xB0, (uint)(chargeCoulomb * 1000 * 3600 * 25 / 32768));
            PutCounter(0xB4, (uint)(dischargeCoulomb * 1000 * 3600 * 25 / 32768));
            UpdateLed();
        }

        private void Integrate()
        {
            var now = Now;
            var dt = now - lastUpdate;
            lastUpdate = now;
            if((regs[0xB8] & 0x80) == 0 || (regs[0xB8] & 0x40) != 0 || dt <= 0)
            {
                return;
            }
            if(Charging)
            {
                chargeCoulomb += ChargeCurrent * dt / 3600;
            }
            else if(batteryPresent && !VbusPresent)
            {
                dischargeCoulomb += DischargeCurrent * dt / 3600;
            }
        }

        private void Put12(byte reg, double value)
        {
            var v = (uint)Math.Max(0, Math.Min(4095, Math.Round(value)));
            adc[reg] = (byte)(v >> 4);
            adc[(byte)(reg + 1)] = (byte)(v & 0xF);
        }

        private void Put13(byte reg, double value)
        {
            var v = (uint)Math.Max(0, Math.Min(8191, Math.Round(value)));
            adc[reg] = (byte)(v >> 5);
            adc[(byte)(reg + 1)] = (byte)(v & 0x1F);
        }

        private void PutCounter(byte reg, uint value)
        {
            for(var i = 0; i < 4; i++)
            {
                adc[(byte)(reg + i)] = (byte)(value >> (24 - 8 * i));
            }
        }

        private void RaiseIrq(int index, int bits)
        {
            regs[0x44 + index] |= (byte)bits;
            UpdateIrq();
        }

        private void UpdateIrq()
        {
            var pending = false;
            for(var i = 0; i < 4; i++)
            {
                pending |= (regs[0x44 + i] & regs[0x40 + i]) != 0;
            }
            pending |= (regs[0x4D] & regs[0x4A]) != 0;
            // open-drain, active low
            Connections[6].Set(!pending);
        }

        private void UpdateRails()
        {
            var on = new[] { Dcdc1On, Dcdc2On, Dcdc3On, Ldo2On, Ldo3On, ExtenOn };
            for(var i = 0; i < 6; i++)
            {
                if(on[i] != railState[i])
                {
                    this.Log(LogLevel.Info, "{0} {1}", RailNames[i], on[i] ? "on" : "off");
                    railState[i] = on[i];
                }
                Connections[i].Set(on[i]);
            }
        }

        private void UpdateLed()
        {
            var ctl = regs[0x32];
            bool lit;
            if((ctl & 0x08) != 0)
            {
                var mode = (ctl >> 4) & 3;    // 0 off(high-Z), 1 1 Hz, 2 4 Hz, 3 low (on)
                lit = mode == 3 || mode == 1 || mode == 2;
            }
            else
            {
                lit = Charging;
            }
            Connections[7].Set(lit && !PoweredOff);
        }

        private double Now => machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;

        private double ChargeTarget => new[] { 4.1, 4.15, 4.2, 4.36 }[(regs[0x33] >> 5) & 3];

        private byte pointer;
        private bool first;
        private double battery = 3.95;
        private bool batteryPresent = true;
        private double vbus = 5.0;
        private bool lastVbus;
        private bool lastCharging;
        private double chargeCoulomb;
        private double dischargeCoulomb;
        private double lastUpdate;
        private readonly bool[] railState = new bool[6];
        private readonly byte[] regs = new byte[256];
        private readonly Dictionary<byte, byte> adc = new Dictionary<byte, byte>();
        private readonly IMachine machine;

        private static readonly string[] RailNames = { "DCDC1", "DCDC2", "DCDC3", "LDO2", "LDO3", "EXTEN" };
    }
}
