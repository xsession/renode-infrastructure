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
    /// Analog Devices ADE7953: single-phase energy metering IC with a voltage channel and two current channels (A: phase,
    /// B: neutral), on I2C (address 0x38) or SPI (both are served; the UART interface is not modelled).
    /// <list type="bullet">
    /// <item>Access: a 16-bit register address, MSB first, then the data, MSB first; the length follows the address: 0x000..0x0FF
    /// and 0x702, 0x800 are 8 bit, 0x100..0x1FF 16 bit, 0x200..0x2FF 24 bit and 0x300..0x3FF the same registers as 32 bit (upper
    /// byte sign-extended). I2C: write = address + data; read = address write, then a repeated-start read. SPI: address, a
    /// byte with bit 7 = 1 for a read, then the data.</item>
    /// <item>Register table 13..15 defaults: LCYCMODE 40h (RSTREAD), CONFIG 8004h (HPFEN, COMM_LOCK), CF1DEN/CF2DEN 3Fh,
    /// CFMODE 0300h, ZXTOUT FFFFh, AP_NOLOAD and VAR_NOLOAD 00E419h, OVLVL/OILVL FFFFFFh, IRQENA 100000h, gains 400000h.
    /// WRITE_PROTECT bits 0..2 lock the 8-, 16- and 24/32-bit registers (WRITE_PROTECT itself stays writable). Register 120h
    /// takes a write only right after 0xAD is written to FEh. LAST_OP (35h read, CAh write), LAST_ADD and LAST_RWDATA (0FFh,
    /// 1FFh, 2FFh/3FFh) follow each access. CONFIG bit 7 (SWRST) resets the part.</item>
    /// <item>Measurements: full-scale inputs (±500 mV peak at PGA gain 1; table 6 gains 1, 2, 4, 8, 16 and 22 on channel A) give
    /// IRMSx = VRMS = 9032007 and xWATT = xVAR = xVA = 4862401; AVGAIN, xIGAIN, xWGAIN, xVARGAIN, xVAGAIN scale by value /
    /// 400000h. PFx = sign of the reactive power × |P| / S in units of 2^-15 (7FFFh = 1). ANGLE_x = delay in 223 kHz periods,
    /// Period = 223 kHz / f − 1.</item>
    /// <item>Energy: xENERGY registers count at 206.9 kHz with full-scale power (one LSB = full-scale power × 4.83 µs), signed
    /// 24 bit with roll-over, ACCMODE normal / positive-only / absolute for active and normal / absolute for reactive energy;
    /// read with reset when LCYCMODE RSTREAD = 1.</item>
    /// <item>IRQSTATA bit 20 (Reset) is set at the end of a reset; RSTIRQSTATA reads and clears. The <see cref="Interrupt"/> pin
    /// (IRQ, active low) is low while a status bit is set whose IRQENA bit is set. GPIO input 0 = RESET (low resets).</item>
    /// </list>
    /// Source: ADE7953 data sheet Rev. B (analog inputs and table 6; rms, active, reactive and apparent power; energy
    /// accumulation; power factor; period; angle; communication: SPI and I2C; write protection; tables 11 and 13..25; power-up
    /// procedure); its register use in the Tasmota and ESPHome drivers (I2C 0x38, 32-bit reads, the 0xFE/0x120 sequence).
    /// Chosen here, not stated in the data sheet: the full-scale apparent power is taken equal to the active and reactive
    /// one; the inputs are rms pin voltages of sine waves and an angle (current lagging the voltage is positive: positive
    /// reactive power and ANGLE); unsigned 32-bit registers are zero-extended; the reset flag is set at once after a reset
    /// (the data sheet gives about 26 ms + 40 ms at power-up and asks drivers to wait at least 100 ms); Version reads 0; reading LAST_OP, LAST_ADD or LAST_RWDATA does not change them.
    /// Not modelled: the offset registers, phase calibration, no-load detection, line-cycle accumulation, PFMODE, peak and
    /// instantaneous waveform registers (read 0), zero-crossing, sag, overcurrent/voltage, CF pulse outputs, CRC (reads
    /// FFFFFFFFh), communication locking, the UART interface.
    /// </summary>
    [Chip("ADE7953", 0x38)]
    public class ADE7953 : SensorChip
    {
        public ADE7953(IMachine machine) : base(machine)
        {
            Reset();
        }

        /// <summary>Voltage channel (VP − VN), rms volts of a sine.</summary>
        [Measures("V", 0, 0.35)] public double Voltage { get; set; }

        /// <summary>Current channel A (IAP − IAN), rms volts of a sine.</summary>
        [Measures("V", 0, 0.35)] public double CurrentA { get; set; }

        /// <summary>Current channel B (IBP − IBN), rms volts of a sine.</summary>
        [Measures("V", 0, 0.35)] public double CurrentB { get; set; }

        /// <summary>Angle by which current A lags the voltage, degrees.</summary>
        [Measures("deg", -180, 180)] public double AngleA { get; set; }

        [Measures("deg", -180, 180)] public double AngleB { get; set; }

        [Measures("Hz", 45, 66)] public double Frequency { get; set; } = 50;

        public uint GetRegister(int address) => ReadRegister(address, false);

        public override void Write(byte[] bytes)
        {
            if(bytes.Length < 2)
            {
                return;
            }
            pointer = bytes[0] << 8 | bytes[1];
            answer.Clear();
            if(bytes.Length > 2)
            {
                uint value = 0;
                for(var i = 2; i < bytes.Length; i++)
                {
                    value = value << 8 | bytes[i];
                }
                if(bytes.Length - 2 == Length(pointer))
                {
                    WriteRegister(pointer, value);
                }
                else
                {
                    this.Log(LogLevel.Warning, "Write of {0} bytes to register {1:X3}h, which has {2}", bytes.Length - 2, pointer, Length(pointer));
                }
            }
        }

        public override byte[] Read(int count = 1)
        {
            if(answer.Count == 0)
            {
                Load(pointer);
            }
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = answer.Count > 0 ? answer.Dequeue() : (byte)0;
            }
            return result;
        }

        public override byte Transmit(byte value)
        {
            byte result = 0;
            if(spiCount < 2)
            {
                spiAddress = (spiAddress << 8 | value) & 0xFFFF;
            }
            else if(spiCount == 2)
            {
                spiRead = (value & 0x80) != 0;
                spiData = 0;
                if(spiRead)
                {
                    Load(spiAddress);
                }
            }
            else if(spiRead)
            {
                result = answer.Count > 0 ? answer.Dequeue() : (byte)0;
            }
            else
            {
                spiData = spiData << 8 | value;
                if(spiCount - 2 == Length(spiAddress))
                {
                    WriteRegister(spiAddress, spiData);
                }
            }
            spiCount++;
            return result;
        }

        public override void FinishTransmission()
        {
            spiCount = 0;
            spiAddress = 0;
            answer.Clear();
        }

        public override void OnGPIO(int number, bool value)
        {
            if(number == 0 && !value)
            {
                Reset();
            }
        }

        protected override void PowerOn()
        {
            registers.Clear();
            registers[0x004] = 0x40;
            registers[0x100] = 0xFFFF;
            registers[0x102] = 0x8004;
            registers[0x103] = 0x3F;
            registers[0x104] = 0x3F;
            registers[0x107] = 0x0300;
            registers[0x203] = 0xE419;
            registers[0x204] = 0xE419;
            registers[0x224] = 0xFFFFFF;
            registers[0x225] = 0xFFFFFF;
            registers[0x22C] = 0x100000;
            for(var a = 0x280; a <= 0x284; a++)
            {
                registers[a] = 0x400000;
            }
            for(var a = 0x28C; a <= 0x290; a++)
            {
                registers[a] = 0x400000;
            }
            Array.Clear(energy, 0, energy.Length);
            Array.Clear(fraction, 0, fraction.Length);
            lastTime = Now;
            unlocked = false;
            lastOp = 0;
            lastAddress = 0;
            last8 = 0;
            last16 = 0;
            last24 = 0;
            status = 1u << 20;                                          // Reset: the start-up sequence is complete
            answer.Clear();
            UpdateIrq();
        }

        protected override void Sample()
        {
        }

        private static int Length(int address)
        {
            if(address == 0x702 || address == 0x800 || address < 0x100)
            {
                return 1;
            }
            if(address < 0x200)
            {
                return 2;
            }
            return address < 0x300 ? 3 : 4;
        }

        private void Load(int address)
        {
            answer.Clear();
            var value = ReadRegister(address, true);
            var length = Length(address);
            for(var i = length - 1; i >= 0; i--)
            {
                answer.Enqueue((byte)(value >> (8 * i)));
            }
            if(address != 0x0FD && address != 0x0FF && address != 0x1FE && address != 0x1FF && address != 0x2FF && address != 0x3FF)
            {
                Note(address, value, 0x35);                             // reading the LAST_* registers leaves them as they are
            }
        }

        private void Note(int address, uint value, byte op)
        {
            lastOp = op;
            lastAddress = (ushort)address;
            switch(Length(address))
            {
            case 1: last8 = (byte)value; break;
            case 2: last16 = (ushort)value; break;
            default: last24 = value & 0xFFFFFF; break;
            }
        }

        private void WriteRegister(int address, uint value)
        {
            var length = Length(address);
            var key = length == 4 ? address - 0x100 : address;
            var protect = registers.TryGetValue(0x040, out var wp) ? wp : 0;
            if(address != 0x040 && (protect & (length == 1 ? 1u : length == 2 ? 2u : 4u)) != 0)
            {
                return;                                                 // write protection
            }
            if(address == 0x120 && !unlocked)
            {
                return;
            }
            unlocked = address == 0xFE && value == 0xAD;
            if(!Writable(key))
            {
                this.Log(LogLevel.Debug, "Write to read-only register {0:X3}h ignored", address);
                return;
            }
            Accumulate();
            registers[key] = value & (length == 1 ? 0xFFu : length == 2 ? 0xFFFFu : 0xFFFFFFu);
            Note(address, value, 0xCA);
            if(key == 0x102 && (value & 0x80) != 0)
            {
                Reset();                                                // SWRST
                return;
            }
            if(key == 0x22C)
            {
                UpdateIrq();
            }
        }

        private static bool Writable(int key)
        {
            switch(key)
            {
            case 0x000: case 0x001: case 0x004: case 0x007: case 0x008: case 0x009: case 0x040: case 0x0FE: case 0x800:
            case 0x100: case 0x101: case 0x102: case 0x103: case 0x104: case 0x107: case 0x108: case 0x109: case 0x110: case 0x120:
            case 0x200: case 0x201: case 0x203: case 0x204: case 0x205: case 0x224: case 0x225: case 0x22C: case 0x22F:
                return true;
            }
            return key >= 0x280 && key <= 0x297;
        }

        private uint ReadRegister(int address, bool sideEffects)
        {
            var length = Length(address);
            var key = length == 4 ? address - 0x100 : address;
            uint value;
            var signed = false;
            switch(key)
            {
            case 0x0FD: value = lastOp; break;
            case 0x0FF: value = last8; break;
            case 0x1FE: value = lastAddress; break;
            case 0x1FF: value = last16; break;
            case 0x2FF: value = last24; break;
            case 0x702: value = 0; break;
            case 0x27F: value = 0xFFFFFFFF; break;                      // CRC (32-bit address 37Fh)
            case 0x10A: value = (ushort)PfCode(0); break;
            case 0x10B: value = (ushort)PfCode(1); break;
            case 0x10C: value = (ushort)AngleCode(AngleA); break;
            case 0x10D: value = (ushort)AngleCode(AngleB); break;
            case 0x10E: value = (uint)Math.Max(0, Math.Min(0xFFFF, Math.Round(ClockPeriod / Math.Max(1, Frequency)) - 1)); break;
            case 0x210: value = PowerCode(2, 0); signed = true; break;
            case 0x211: value = PowerCode(2, 1); signed = true; break;
            case 0x212: value = PowerCode(0, 0); signed = true; break;
            case 0x213: value = PowerCode(0, 1); signed = true; break;
            case 0x214: value = PowerCode(1, 0); signed = true; break;
            case 0x215: value = PowerCode(1, 1); signed = true; break;
            case 0x21A: value = Rms(CurrentA * PgaI(0) * Gain(0x280)); break;
            case 0x21B: value = Rms(CurrentB * PgaI(1) * Gain(0x28C)); break;
            case 0x21C: value = Rms(Voltage * PgaV() * Gain(0x281)); break;
            case 0x21E: case 0x21F: case 0x220: case 0x221: case 0x222: case 0x223:
                Accumulate();
                var e = key - 0x21E;
                value = (uint)energy[e] & 0xFFFFFF;
                signed = true;
                if(sideEffects && (Register(0x004) & 0x40) != 0)
                {
                    energy[e] = 0;                                      // read with reset
                }
                break;
            case 0x22D: value = status; break;
            case 0x22E:
                value = status;
                if(sideEffects)
                {
                    status = 0;
                    UpdateIrq();
                }
                break;
            case 0x230: case 0x231: value = 0; break;
            default:
                value = Register(key);
                signed = key == 0x108 || key == 0x109 || (key >= 0x285 && key <= 0x297 && !(key >= 0x28C && key <= 0x290) && key != 0x293 && key != 0x294);
                break;
            }
            if(length == 4 && key != 0x27F)
            {
                value &= 0xFFFFFF;
                if(signed && (value & 0x800000) != 0)
                {
                    value |= 0xFF000000;
                }
            }
            return value;
        }

        private uint Register(int key) => registers.TryGetValue(key, out var v) ? v : 0;

        private double Gain(int key) => Register(key) / 4194304.0;

        private double PgaV() => Pga(Register(0x007) & 7, false);

        private double PgaI(int channel) => Pga(Register(channel == 0 ? 0x008 : 0x009) & 7, channel == 0);

        private static double Pga(uint code, bool allow22)
        {
            switch(code)
            {
            case 0: return 1;
            case 1: return 2;
            case 2: return 4;
            case 3: return 8;
            case 4: return 16;
            case 5: return allow22 ? 22 : 1;
            default: return 1;
            }
        }

        private static uint Rms(double pinVolts)
        {
            var code = Math.Round(pinVolts / FullScaleRms * RmsFullScaleCode);
            return (uint)Math.Max(0, Math.Min(0xFFFFFF, code));
        }

        // kind 0: active, 1: reactive, 2: apparent; result as a fraction of the full-scale power
        private double Power(int kind, int channel)
        {
            var v = Voltage * PgaV() * Gain(0x281) / FullScaleRms;
            var i = channel == 0 ? CurrentA * PgaI(0) * Gain(0x280) : CurrentB * PgaI(1) * Gain(0x28C);
            i /= FullScaleRms;
            var theta = (channel == 0 ? AngleA : AngleB) * Math.PI / 180;
            var b = channel == 0 ? 0x282 : 0x28E;
            switch(kind)
            {
            case 0: return v * i * Math.Cos(theta) * Gain(b);
            case 1: return v * i * Math.Sin(theta) * Gain(b + 1);
            default: return v * i * Gain(b + 2);
            }
        }

        private uint PowerCode(int kind, int channel)
        {
            var code = Math.Round(Power(kind, channel) * PowerFullScaleCode);
            return (uint)(int)Math.Max(-8388608, Math.Min(8388607, code)) & 0xFFFFFF;
        }

        private short PfCode(int channel)
        {
            var theta = (channel == 0 ? AngleA : AngleB) * Math.PI / 180;
            var s = Power(2, channel);
            if(s == 0)
            {
                return 0;
            }
            var pf = Math.Abs(Math.Cos(theta)) * (Math.Sin(theta) < 0 ? -1 : 1);
            return (short)Math.Max(-32768, Math.Min(32767, Math.Round(pf * 32768)));
        }

        private short AngleCode(double degrees)
        {
            var code = Math.Round(degrees / 360 / Math.Max(1, Frequency) * ClockPeriod);
            return (short)Math.Max(-32768, Math.Min(32767, code));
        }

        private void Accumulate()
        {
            var now = Now;
            var seconds = now - lastTime;
            lastTime = now;
            if(seconds <= 0)
            {
                return;
            }
            var accmode = Register(0x201);
            for(var channel = 0; channel < 2; channel++)
            {
                for(var kind = 0; kind < 3; kind++)
                {
                    var power = Power(kind, channel);
                    var mode = kind == 0 ? accmode >> (2 * channel) & 3 : kind == 1 ? accmode >> (4 + 2 * channel) & 3 : 0;
                    if(mode == 1 && kind == 0)
                    {
                        power = Math.Max(0, power);                     // positive-only
                    }
                    else if(mode == 2)
                    {
                        power = Math.Abs(power);                        // absolute
                    }
                    var index = kind * 2 + channel;
                    fraction[index] += power * EnergyRate * seconds;
                    var whole = Math.Truncate(fraction[index]);
                    fraction[index] -= whole;
                    var sum = energy[index] + (long)whole;
                    energy[index] = ((sum + 0x800000) & 0xFFFFFF) - 0x800000;   // 24-bit roll-over
                }
            }
        }

        private void UpdateIrq()
        {
            Interrupt.Set((status & Register(0x22C)) == 0);             // IRQ is active low
        }

        private readonly Dictionary<int, uint> registers = new Dictionary<int, uint>();
        private readonly Queue<byte> answer = new Queue<byte>();
        private readonly long[] energy = new long[6];
        private readonly double[] fraction = new double[6];
        private int pointer, spiCount, spiAddress;
        private uint spiData, status, last24;
        private bool spiRead, unlocked;
        private byte lastOp, last8;
        private ushort lastAddress, last16;
        private double lastTime;

        private static readonly double FullScaleRms = 0.5 / Math.Sqrt(2);
        private const double RmsFullScaleCode = 9032007;
        private const double PowerFullScaleCode = 4862401;
        private const double EnergyRate = 206.9e3;                      // LSB per second at full-scale power
        private const double ClockPeriod = 223e3;
    }
}
