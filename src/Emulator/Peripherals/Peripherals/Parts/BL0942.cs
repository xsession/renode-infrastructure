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
    /// Shanghai Belling BL0942 single-phase energy metering chip on its UART (4800 baud, 8N1), as smart plugs use it with a
    /// 1 mOhm shunt and a 5 x 390 kOhm / 510 Ohm voltage divider. Attach it by passing an MCU UART as <c>uart</c>.
    /// <para>The host reads all measurements with the two bytes 0x58|address, 0xAA; the chip answers 23 bytes: 0x55, I_RMS,
    /// V_RMS, I_FAST_RMS, WATT (signed), CF_CNT (24 bits each, low byte first), FREQ (16 bits), four status / reserved
    /// bytes and a checksum, (0x58|address + the 22 bytes) XOR 0xFF (the layout and checksum ESPHome's bl0942 component
    /// parses). <c>address</c> is the A1/A2 pin address (0..3). Writes 0xA8|address, register, three data bytes (low
    /// first), checksum are stored; a read 0x58|address, register of a stored register (MODE 0x19 reads 0x87 after reset)
    /// is answered with its three bytes and the checksum.</para>
    /// <para>Values (the data sheet's transfer functions with this front end, as ESPHome's constants give them): V_RMS =
    /// 15883.34 per volt, I_RMS = 251065.68 per ampere, WATT = 623.027 per watt, CF_CNT counts one pulse per
    /// 419430.4 / WATT seconds (5347.48 a kWh), FREQ = 1 000 000 / line frequency. Set <see cref="Voltage"/>,
    /// <see cref="Current"/>, <see cref="PowerFactor"/> (negative power: energy flowing back) and <see cref="Frequency"/>;
    /// <see cref="EnergyCount"/> counts with the power over virtual time.</para>
    /// Not in the sources read, so chosen here: the header byte 0x55 (ESPHome resynchronises on the checksum and does not
    /// check it), the status bytes (0), I_FAST_RMS equal to I_RMS, single reads of the measurement registers (their
    /// addresses were not confirmed: not answered), the answer delay (2 ms), baud-rate changes by MODE (not modelled; the
    /// module stays at 4800), SPI mode (not modelled), the no-load threshold (none).
    /// </summary>
    public class BL0942 : IUART
    {
        public BL0942(IMachine machine, IUART uart = null, int address = 0)
        {
            this.machine = machine;
            this.uart = uart;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Address = address & 3;
            lastUpdate = PartTime.Now(machine);
            Reset();
        }

        public uint BaudRate => 4800;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public int Address { get; }

        public double Voltage
        {
            get => voltage;
            set
            {
                Accumulate();
                voltage = value;
            }
        }

        public double Current
        {
            get => current;
            set
            {
                Accumulate();
                current = value;
            }
        }

        /// <summary>Power factor, -1..1 (negative: power flows back to the line).</summary>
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

        public double Power => voltage * current * powerFactor;

        /// <summary>CF_CNT (24 bits, wraps).</summary>
        public long EnergyCount
        {
            get
            {
                Accumulate();
                return (long)Math.Floor(count) & 0xFFFFFF;
            }
            set
            {
                Accumulate();
                count = value;
            }
        }

        public double VoltageScale { get; set; } = 15883.34116;
        public double CurrentScale { get; set; } = 251065.6814;
        public double PowerScale { get; set; } = 623.0270705;

        public double AnswerDelay { get; set; } = 0.002;

        public int Packets { get; private set; }

        public void Reset()
        {
            rx.Clear();
            registers.Clear();
            registers[0x19] = 0x87;
            Packets = 0;
        }

        public void WriteChar(byte value)
        {
            if(rx.Count == 0 && value != (0x58 | Address) && value != (0xA8 | Address))
            {
                return;
            }
            rx.Add(value);
            if(rx[0] == (0x58 | Address) && rx.Count == 2)
            {
                var reg = rx[1];
                rx.Clear();
                if(reg == 0xAA)
                {
                    SendPacket();
                }
                else if(registers.TryGetValue(reg, out var v))
                {
                    var r = new List<byte> { (byte)v, (byte)(v >> 8), (byte)(v >> 16) };
                    var sum = (0x58 | Address) + reg + r[0] + r[1] + r[2];
                    r.Add((byte)(~sum & 0xFF));
                    Send(r);
                }
                else
                {
                    this.Log(LogLevel.Debug, "BL0942: read of register 0x{0:X2} not modelled", reg);
                }
            }
            else if(rx[0] == (0xA8 | Address) && rx.Count == 6)
            {
                var f = rx.ToArray();
                rx.Clear();
                var sum = f[0] + f[1] + f[2] + f[3] + f[4];
                if((~sum & 0xFF) != f[5])
                {
                    this.Log(LogLevel.Warning, "BL0942: write with a wrong checksum");
                    return;
                }
                registers[f[1]] = f[2] | (f[3] << 8) | (f[4] << 16);
            }
        }

        private void SendPacket()
        {
            Packets++;
            var irms = Clamp24(Math.Abs(current) * CurrentScale);
            var vrms = Clamp24(Math.Abs(voltage) * VoltageScale);
            var watt = (int)Math.Max(-0x800000, Math.Min(0x7FFFFF, Math.Round(Power * PowerScale)));
            var freq = Frequency > 0 ? (int)Math.Min(0xFFFF, Math.Round(1e6 / Frequency)) : 0xFFFF;
            var p = new List<byte> { 0x55 };
            void Add24(int v)
            {
                p.Add((byte)v);
                p.Add((byte)(v >> 8));
                p.Add((byte)(v >> 16));
            }
            Add24(irms);
            Add24(vrms);
            Add24(irms);
            Add24(watt & 0xFFFFFF);
            Add24((int)EnergyCount);
            p.Add((byte)freq);
            p.Add((byte)(freq >> 8));
            p.AddRange(new byte[] { 0, 0, 0, 0 });
            var sum = 0x58 | Address;
            foreach(var b in p)
            {
                sum += b;
            }
            p.Add((byte)((sum & 0xFF) ^ 0xFF));
            Send(p);
        }

        private static int Clamp24(double v) => (int)Math.Max(0, Math.Min(0xFFFFFF, Math.Round(v)));

        private void Send(List<byte> bytes)
        {
            var data = bytes.ToArray();
            PartTime.After(machine, AnswerDelay, () =>
            {
                if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
                {
                    return;
                }
                foreach(var b in data)
                {
                    CharReceived?.Invoke(b);
                    uart?.WriteChar(b);
                }
            });
        }

        private void Accumulate()
        {
            var now = PartTime.Now(machine);
            // one CF pulse per 1638.4 * 256 / WATT seconds
            count += Math.Abs(Power * PowerScale) * (now - lastUpdate) / 419430.4;
            lastUpdate = now;
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> rx = new List<byte>();
        private readonly Dictionary<int, int> registers = new Dictionary<int, int>();
        private double voltage = 230, current, powerFactor = 1, count, lastUpdate;
    }
}
