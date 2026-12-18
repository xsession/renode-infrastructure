//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Peacefair PZEM-004T v3.0 AC power meter module, a Modbus RTU slave on its isolated UART (9600 8N1). Attach it by
    /// passing an MCU UART (or a <see cref="PinUART"/>) as <c>uart</c>.
    /// <para>Requests (each with the Modbus CRC-16, low byte first) are answered when addressed to <see cref="Address"/>
    /// (1..0xF7, default 1) or to the general address 0xF8 (the one the PZEM004Tv30 library uses by default):</para>
    /// <list type="bullet">
    /// <item>0x04 read input registers 0x0000-0x0009: voltage (0.1 V), current (0.001 A, 32 bits: low word in 0x0001,
    /// high word in 0x0002), power (0.1 W, 0x0003/0x0004), energy (1 Wh, 0x0005/0x0006), frequency (0.1 Hz), power factor
    /// (0.01), alarm (0xFFFF when the power is at or above the threshold, else 0).</item>
    /// <item>0x03 read holding registers 0x0001 (power alarm threshold, 1 W) and 0x0002 (address); 0x06 writes one of them
    /// (the answer echoes the request; a new address is used from the next request).</item>
    /// <item>0x42 resets the energy (the answer echoes the 4 bytes).</item>
    /// </list>
    /// The register layout, scales, word order and commands are those of the PZEM-004T v3.0 user manual as the PZEM004Tv30
    /// library (mandulaj, MIT) reads them. <see cref="Energy"/> (Wh) counts up with <see cref="Power"/> over virtual time.
    /// Not in the sources read, so chosen here: the error answers (function | 0x80 and the standard Modbus exception codes
    /// 01 illegal function, 02 illegal address, 03 illegal value), calibration (0x41) is answered with error 01, the
    /// default threshold (23000 W) and the answer delay (<see cref="AnswerDelay"/>, 10 ms), frames are separated by a
    /// line silence of 3.5 characters (Modbus RTU), and requests with a wrong CRC get no answer. Not modelled: the measuring
    /// ranges (80-260 V, 0-100 A) and their resolution limits.
    /// </summary>
    public class PZEM004T : IUART
    {
        public PZEM004T(IMachine machine, IUART uart = null, int address = 1)
        {
            this.machine = machine;
            this.uart = uart;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Address = address;
            lastUpdate = PartTime.Now(machine);
        }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public int Address { get; set; }

        /// <summary>V rms.</summary>
        public double Voltage
        {
            get => voltage;
            set
            {
                Accumulate();
                voltage = value;
            }
        }

        /// <summary>A rms.</summary>
        public double Current
        {
            get => current;
            set
            {
                Accumulate();
                current = value;
            }
        }

        public double PowerFactor
        {
            get => powerFactor;
            set
            {
                Accumulate();
                powerFactor = value;
            }
        }

        public double Frequency { get; set; } = 50;

        /// <summary>Active power, W.</summary>
        public double Power => Voltage * Current * PowerFactor;

        /// <summary>Energy, Wh.</summary>
        public double Energy
        {
            get
            {
                Accumulate();
                return energy;
            }
            set
            {
                Accumulate();
                energy = Math.Max(0, value);
            }
        }

        /// <summary>Power alarm threshold, W.</summary>
        public int AlarmThreshold { get; set; } = 23000;

        public bool Alarm => Power >= AlarmThreshold;

        public double AnswerDelay { get; set; } = 0.010;

        public int Requests { get; private set; }

        public int Errors { get; private set; }

        public void Reset()
        {
            rx.Clear();
            Requests = 0;
            Errors = 0;
        }

        public void WriteChar(byte value)
        {
            var now = PartTime.Now(machine);
            if(rx.Count > 0 && now - lastByte > 3.5 * 10 / BaudRate)
            {
                rx.Clear();
            }
            lastByte = now;
            rx.Add(value);
            var length = ExpectedLength();
            if(length > 0 && rx.Count >= length)
            {
                var frame = rx.GetRange(0, length).ToArray();
                rx.Clear();
                Handle(frame);
            }
        }

        private int ExpectedLength()
        {
            if(rx.Count < 2)
            {
                return 0;
            }
            switch(rx[1])
            {
            case 0x03:
            case 0x04:
            case 0x06:
                return 8;
            case 0x42:
                return 4;
            case 0x41:
                return 6;
            default:
                return 4;   // unknown function: address, function, CRC
            }
        }

        private void Handle(byte[] f)
        {
            if(Crc(f, f.Length - 2) != (f[f.Length - 2] | (f[f.Length - 1] << 8)))
            {
                this.Log(LogLevel.Warning, "PZEM-004T: request with a wrong CRC");
                return;
            }
            if(f[0] != Address && f[0] != 0xF8)
            {
                return;
            }
            Requests++;
            var addr = f[0];
            int U16(int i) => (f[i] << 8) | f[i + 1];
            switch(f[1])
            {
            case 0x04:
            {
                int start = U16(2), count = U16(4);
                if(count < 1 || start + count > 10)
                {
                    Error(addr, 0x04, 0x02);
                    return;
                }
                var regs = InputRegisters();
                var r = new List<byte> { addr, 0x04, (byte)(2 * count) };
                for(var i = start; i < start + count; i++)
                {
                    r.Add((byte)(regs[i] >> 8));
                    r.Add((byte)regs[i]);
                }
                Answer(r);
                break;
            }
            case 0x03:
            {
                int start = U16(2), count = U16(4);
                if(count < 1 || start < 1 || start + count > 3)
                {
                    Error(addr, 0x03, 0x02);
                    return;
                }
                var r = new List<byte> { addr, 0x03, (byte)(2 * count) };
                for(var i = start; i < start + count; i++)
                {
                    var v = i == 1 ? AlarmThreshold : Address;
                    r.Add((byte)(v >> 8));
                    r.Add((byte)v);
                }
                Answer(r);
                break;
            }
            case 0x06:
            {
                int reg = U16(2), value = U16(4);
                if(reg == 1)
                {
                    AlarmThreshold = value;
                }
                else if(reg == 2)
                {
                    if(value < 1 || value > 0xF7)
                    {
                        Error(addr, 0x06, 0x03);
                        return;
                    }
                    Address = value;
                }
                else
                {
                    Error(addr, 0x06, 0x02);
                    return;
                }
                Answer(new List<byte>(f).GetRange(0, 6));
                break;
            }
            case 0x42:
                Energy = 0;
                Answer(new List<byte> { addr, 0x42 });
                break;
            default:
                Error(addr, f[1], 0x01);
                break;
            }
        }

        private int[] InputRegisters()
        {
            var amps = (long)Math.Round(Math.Max(0, Current) * 1000);
            var power = (long)Math.Round(Math.Max(0, Power) * 10);
            var wh = (long)Math.Floor(Energy);
            return new[]
            {
                (int)Math.Round(Math.Max(0, Voltage) * 10) & 0xFFFF,
                (int)(amps & 0xFFFF), (int)((amps >> 16) & 0xFFFF),
                (int)(power & 0xFFFF), (int)((power >> 16) & 0xFFFF),
                (int)(wh & 0xFFFF), (int)((wh >> 16) & 0xFFFF),
                (int)Math.Round(Frequency * 10) & 0xFFFF,
                (int)Math.Round(Math.Max(0, Math.Min(1, PowerFactor)) * 100),
                Alarm ? 0xFFFF : 0,
            };
        }

        private void Error(byte addr, byte function, byte code)
        {
            Errors++;
            Answer(new List<byte> { addr, (byte)(function | 0x80), code });
        }

        private void Answer(List<byte> body)
        {
            var crc = Crc(body.ToArray(), body.Count);
            body.Add((byte)crc);
            body.Add((byte)(crc >> 8));
            var bytes = body.ToArray();
            PartTime.After(machine, AnswerDelay, () =>
            {
                if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
                {
                    return;
                }
                foreach(var b in bytes)
                {
                    CharReceived?.Invoke(b);
                    uart?.WriteChar(b);
                }
            });
        }

        private void Accumulate()
        {
            var now = PartTime.Now(machine);
            energy += Math.Max(0, Power) * (now - lastUpdate) / 3600;
            lastUpdate = now;
        }

        /// <summary>Modbus CRC-16 (polynomial 0xA001 reflected, start 0xFFFF).</summary>
        public static int Crc(byte[] data, int length)
        {
            var crc = 0xFFFF;
            for(var i = 0; i < length; i++)
            {
                crc ^= data[i];
                for(var b = 0; b < 8; b++)
                {
                    crc = (crc & 1) != 0 ? (crc >> 1) ^ 0xA001 : crc >> 1;
                }
            }
            return crc;
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> rx = new List<byte>();
        private double energy, lastUpdate, lastByte;
        private double voltage = 230, current, powerFactor = 1;
    }
}
