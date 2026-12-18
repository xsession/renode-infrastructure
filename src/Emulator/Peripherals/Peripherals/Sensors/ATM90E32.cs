//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Parts;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Microchip (Atmel) ATM90E32AS: poly-phase energy metering IC, here in Normal power mode on its SPI slave port.
    /// <list type="bullet">
    /// <item>SPI (4.2): one register per CS-low transaction: a 16-bit word (bit 15: 1 read, 0 write; bits 9..0 the address,
    /// bits 14..10 don't care), then 16 data bits. A write takes effect when CS goes high after exactly 32 SCLKs; a read is
    /// taken after 16 SCLKs (the address), then updates LastSPIData (78h); read-and-clear energy registers clear there.</item>
    /// <item>Registers 00h..6Fh hold the configuration with the power-on values of the data sheet's register descriptions (MeterEn
    /// 0000h, ChannelMapI 0210h, ChannelMapU 0654h, SagPeakDetCfg 143Fh, OVth C000h, ZXConfig 0001h, SagTh 1000h, PhaseLossTh
    /// 0400h, InWarnTh FFFFh, OIth C000h, FreqLoTh 1324h, FreqHiTh 13ECH, PMPwrCtrl 010Fh, F0 5000, T0 25, PLconst 0861C468h,
    /// MMode0 0087h, Ugain/Igain 8000h, the rest 0000h). SoftReset (70h) = 789Ah resets the part; it reads 0.</item>
    /// <item>Measurements (tables 13..15): Urms 0.01 V, Irms 0.001 A (unsigned 16 bit, lower words at E9h..EFh), P/Q/S 32-bit
    /// two's complement × 0.00032 W/var/VA (high word B0h..BBh, low word C0h..CBh), PF signed × 0.001, Freq 0.01 Hz, PAngle
    /// 0.1° (0..360), UangleA 0, Temp signed 1 °C, UPeak = reg · Ugain / (100 · 2^13) V, IPeak = reg · Igain / (1000 · 2^13) A.
    /// Totals (T) follow MMode0 EnPA/EnPB/EnPC and ABSEnP/ABSEnQ.</item>
    /// <item>Energy (3.5.1, table 11): only while a MeterEn bit is set; forward and reverse active and reactive and apparent
    /// energy per phase and total, resolution 0.01 CF, cleared after read; one CF = 1 kWh / meter constant.</item>
    /// <item>GPIO input 0 = RESET (low resets).</item>
    /// </list>
    /// Source: ATM90E32AS data sheet Atmel-46003B (4 SPI interface, 5 register list and descriptions, 3.3 reset, 3.5 metering);
    /// the register use of the ESPHome atm90e32 component (read frame 80h|addr, write frame, SoftReset, CfgRegAccEn 55AAh).
    /// Chosen here, not stated in the data sheet (it leaves the pin-to-register transfer to calibration): the properties are
    /// the line values the part reports with Ugain = Igain = 8000h, and a reported rms value scales with Ugain / 8000h and
    /// Igain / 8000h; the offset, PQGain and phase registers have no effect; the powers are computed from the scaled Urms,
    /// Irms and the power factor (Q positive for a lagging load); the low words hold the fraction of the high word × 65536;
    /// values are taken at the moment of the read (the part updates them about every second); one CF is
    /// 1 kWh / 3200 (the data sheet's example meter constant) at the default PL_constant 0861C468h and scales with
    /// PL_constant. Not modelled: channel mapping, the harmonic and fundamental split (fundamental = total, harmonic = 0),
    /// thresholds, EMMState and IRQ/WARN/CF/ZX pins, CRC (CRCDigest reads 0), the PM pins and the low-power modes.
    /// </summary>
    [Chip("ATM90E32", 0)]
    public class ATM90E32 : SensorChip
    {
        public ATM90E32(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("V", 0, 655)] public double VoltageA { get => volts[0]; set => volts[0] = value; }
        [Measures("V", 0, 655)] public double VoltageB { get => volts[1]; set => volts[1] = value; }
        [Measures("V", 0, 655)] public double VoltageC { get => volts[2]; set => volts[2] = value; }
        [Measures("A", 0, 65)] public double CurrentA { get => amps[0]; set => amps[0] = value; }
        [Measures("A", 0, 65)] public double CurrentB { get => amps[1]; set => amps[1] = value; }
        [Measures("A", 0, 65)] public double CurrentC { get => amps[2]; set => amps[2] = value; }
        /// <summary>Power factor per phase, −1..1 (negative: reverse power).</summary>
        [Measures("", -1, 1)] public double PowerFactorA { get => factors[0]; set => factors[0] = value; }
        [Measures("", -1, 1)] public double PowerFactorB { get => factors[1]; set => factors[1] = value; }
        [Measures("", -1, 1)] public double PowerFactorC { get => factors[2]; set => factors[2] = value; }
        [Measures("Hz", 45, 65)] public double Frequency { get; set; } = 50;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        public ushort GetRegister(int address) => ReadRegister(address & 0x3FF, false);

        public override void Write(byte[] bytes)
        {
            this.Log(LogLevel.Warning, "This chip has no I2C port");
        }

        public override byte[] Read(int count = 1)
        {
            return new byte[count];
        }

        public override byte Transmit(byte value)
        {
            byte answer = 0;
            if(count == 0)
            {
                command = value << 8;
            }
            else if(count == 1)
            {
                command |= value;
                if((command & 0x8000) != 0)
                {
                    readValue = ReadRegister(command & 0x3FF, true);   // 16 SCLKs: the read happens
                    lastSpiData = readValue;
                }
            }
            else if(count < 4)
            {
                if((command & 0x8000) != 0)
                {
                    answer = count == 2 ? (byte)(readValue >> 8) : (byte)readValue;
                }
                else
                {
                    data = data << 8 | value;
                }
            }
            count++;
            return answer;
        }

        public override void FinishTransmission()
        {
            if(count == 4 && (command & 0x8000) == 0)
            {
                WriteRegister(command & 0x3FF, (ushort)data);           // exactly 32 SCLKs
            }
            count = 0;
            data = 0;
        }

        public override void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                if(!value)
                {
                    Reset();
                }
            }
        }

        protected override void PowerOn()
        {
            Array.Clear(config, 0, config.Length);
            config[0x01] = 0x0210;
            config[0x02] = 0x0654;
            config[0x05] = 0x143F;
            config[0x06] = 0xC000;
            config[0x07] = 0x0001;
            config[0x08] = 0x1000;
            config[0x09] = 0x0400;
            config[0x0A] = 0xFFFF;
            config[0x0B] = 0xC000;
            config[0x0C] = 0x1324;
            config[0x0D] = 0x13EC;
            config[0x0E] = 0x010F;
            config[0x22] = 5000;
            config[0x23] = 25;
            config[0x31] = 0x0861;
            config[0x32] = 0xC468;
            config[0x33] = 0x0087;
            for(var i = 0x61; i <= 0x6A; i += 4)
            {
                config[i] = 0x8000;
                config[i + 1] = 0x8000;
            }
            lastSpiData = 0;
            access = 0;
            Array.Clear(energy, 0, energy.Length);
            Array.Clear(balance, 0, balance.Length);
            lastTime = Now;
            count = 0;
        }

        protected override void Sample()
        {
        }

        private void WriteRegister(int address, ushort value)
        {
            Accumulate();
            if(address < 0x70)
            {
                config[address] = value;
            }
            else if(address == 0x70)
            {
                if(value == 0x789A)
                {
                    Reset();
                    return;
                }
            }
            else if(address == 0x7F)
            {
                access = value;
            }
            else if(address == 0x78 || address == 0x73 || address == 0x74 || address == 0x75 || address == 0x76 || address == 0x7A)
            {
                // status, interrupt and CRC registers: not modelled
            }
            else
            {
                this.Log(LogLevel.Debug, "Write to read-only register {0:X2}h", address);
            }
            lastSpiData = value;
        }

        private ushort ReadRegister(int address, bool clear)
        {
            if(address < 0x70)
            {
                return config[address];
            }
            switch(address)
            {
            case 0x78: return lastSpiData;
            case 0x7F: return access;
            }
            if(address >= 0x80 && address <= 0xAF)
            {
                Accumulate();
                var e = EnergyIndex(address);
                if(e < 0)
                {
                    return 0;                                           // harmonic energy
                }
                var value = (ushort)Math.Min(0xFFFF, energy[e]);
                if(clear && address <= 0x93)
                {
                    energy[e] -= value;
                }
                return value;
            }
            if(address >= 0xB0 && address <= 0xBF)
            {
                var kind = (address - 0xB0) / 4;
                var phase = (address - 0xB0) % 4;
                if(kind == 3)
                {
                    return (ushort)(short)Math.Round(PowerFactor(phase) * 1000);
                }
                return (ushort)(Power32(kind, phase) >> 16);
            }
            if(address >= 0xC0 && address <= 0xCB)
            {
                return (ushort)Power32((address - 0xC0) / 4, (address - 0xC0) % 4);
            }
            if(address >= 0xD0 && address <= 0xD7)
            {
                var harmonic = address >= 0xD4;
                return harmonic ? (ushort)0 : (ushort)(Power32(0, address - 0xD0) >> 16);
            }
            if(address >= 0xE0 && address <= 0xE7)
            {
                var harmonic = address >= 0xE4;
                return harmonic ? (ushort)0 : (ushort)Power32(0, address - 0xE0);
            }
            if(address >= 0xD9 && address <= 0xDB)
            {
                return (ushort)(Fixed(Urms(address - 0xD9) * 100) >> 16);
            }
            if(address == 0xDC)
            {
                return (ushort)(Fixed(NeutralCurrent() * 1000) >> 16);
            }
            if(address >= 0xDD && address <= 0xDF)
            {
                return (ushort)(Fixed(Irms(address - 0xDD) * 1000) >> 16);
            }
            if(address >= 0xE9 && address <= 0xEB)
            {
                return (ushort)Fixed(Urms(address - 0xE9) * 100);
            }
            if(address >= 0xED && address <= 0xEF)
            {
                return (ushort)Fixed(Irms(address - 0xED) * 1000);
            }
            if(address >= 0xF1 && address <= 0xF3)
            {
                var p = address - 0xF1;
                return Clip16(Urms(p) * Math.Sqrt(2) * 100 * 8192 / config[0x61 + 4 * p]);
            }
            if(address >= 0xF5 && address <= 0xF7)
            {
                var p = address - 0xF5;
                return Clip16(Irms(p) * Math.Sqrt(2) * 1000 * 8192 / config[0x62 + 4 * p]);
            }
            switch(address)
            {
            case 0xF8: return Clip16(Frequency * 100);
            case 0xF9:
            case 0xFA:
            case 0xFB:
                var f = Math.Max(-1, Math.Min(1, factors[address - 0xF9]));
                return Clip16(Math.Round(Math.Acos(f) * 1800 / Math.PI) % 3600);
            case 0xFC: return (ushort)(short)Math.Round(Temperature);
            case 0xFD: return 0;
            case 0xFE: return 1200;                                     // 120.0°, 240.0° for a 3P4W sequence (a choice)
            case 0xFF: return 2400;
            }
            return 0;
        }

        private double Urms(int phase) => Math.Max(0, volts[phase]) * config[0x61 + 4 * phase] / 32768.0;

        private double Irms(int phase) => Math.Max(0, amps[phase]) * config[0x62 + 4 * phase] / 32768.0;

        private double NeutralCurrent()
        {
            double re = 0, im = 0;
            for(var p = 0; p < 3; p++)
            {
                var angle = -2 * Math.PI * p / 3 - Math.Acos(Math.Max(-1, Math.Min(1, factors[p])));
                re += Irms(p) * Math.Cos(angle);
                im += Irms(p) * Math.Sin(angle);
            }
            return Math.Sqrt(re * re + im * im);
        }

        // kind 0: active, 1: reactive, 2: apparent; phase 0: total, 1..3: A..C (watts, vars, VA)
        private double Power(int kind, int phase)
        {
            if(phase == 0)
            {
                var mmode0 = config[0x33];
                var absolute = kind == 0 ? (mmode0 & 0x08) != 0 : kind == 1 && (mmode0 & 0x10) != 0;
                double sum = 0;
                for(var p = 1; p <= 3; p++)
                {
                    if((mmode0 & (1 << (3 - p))) != 0)
                    {
                        var v = Power(kind, p);
                        sum += absolute ? Math.Abs(v) : v;
                    }
                }
                return sum;
            }
            var i = phase - 1;
            var s = Urms(i) * Irms(i);
            var pf = Math.Max(-1, Math.Min(1, factors[i]));
            switch(kind)
            {
            case 0: return s * pf;
            case 1: return s * Math.Sqrt(1 - pf * pf);
            default: return s;
            }
        }

        private double PowerFactor(int phase)
        {
            var s = Power(2, phase);
            return s == 0 ? 0 : Power(0, phase) / s;
        }

        private uint Power32(int kind, int phase)
        {
            var code = Math.Round(Power(kind, phase) / 0.00032);
            return (uint)(int)Math.Max(int.MinValue, Math.Min(int.MaxValue, code));
        }

        private static uint Fixed(double value) => (uint)Math.Max(0, Math.Min(uint.MaxValue, Math.Round(value * 65536)));

        private static ushort Clip16(double value) => (ushort)Math.Max(0, Math.Min(0xFFFF, Math.Round(value)));

        // energy index: 0..19 the regular registers 80h..93h; fundamental A0h..A7h read 0..7 without clearing them; harmonic: -1
        private static int EnergyIndex(int address)
        {
            if(address <= 0x93)
            {
                return address - 0x80;
            }
            if(address >= 0xA0 && address <= 0xA7)
            {
                return address - 0xA0;
            }
            return -1;
        }

        private void Accumulate()
        {
            var now = Now;
            var seconds = now - lastTime;
            lastTime = now;
            if(seconds <= 0 || (config[0x00] & 0xFF) == 0)
            {
                return;                                                 // metering off: no accumulation
            }
            var plConstant = (uint)config[0x31] << 16 | config[0x32];
            if(plConstant == 0)
            {
                return;
            }
            // 0.01 CF in watt-seconds: 1 kWh / 3200 / 100 at the default PL_constant
            var step = 3.6e6 / MeterConstant / 100 * plConstant / DefaultPlConstant;
            for(var phase = 0; phase <= 3; phase++)
            {
                for(var kind = 0; kind < 3; kind++)
                {
                    var joules = Power(kind, phase) * seconds;
                    var b = kind * 4 + phase;
                    if(kind == 2)
                    {
                        AddEnergy(16 + phase, Math.Abs(joules), step, b);
                        continue;
                    }
                    balance[b] += joules;
                    while(balance[b] >= step)
                    {
                        balance[b] -= step;
                        energy[kind * 8 + phase]++;                     // forward
                    }
                    while(balance[b] <= -step)
                    {
                        balance[b] += step;
                        energy[kind * 8 + 4 + phase]++;                 // reverse
                    }
                }
            }
        }

        private void AddEnergy(int index, double joules, double step, int b)
        {
            balance[b] += joules;
            while(balance[b] >= step)
            {
                balance[b] -= step;
                energy[index]++;
            }
        }

        private readonly double[] volts = new double[3];
        private readonly double[] amps = new double[3];
        private readonly double[] factors = { 1, 1, 1 };
        private readonly ushort[] config = new ushort[0x70];
        private readonly long[] energy = new long[20];
        private readonly double[] balance = new double[12];
        private ushort lastSpiData, access, readValue;
        private int count, command, data;
        private double lastTime;

        private const double MeterConstant = 3200;
        private const uint DefaultPlConstant = 0x0861C468;
    }
}
