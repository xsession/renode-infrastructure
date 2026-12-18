//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Chipsea CSE7766 single-phase energy metering chip (Sonoff POW R2 and others), a transmit-only UART device at 4800 baud,
    /// 8 data bits, even parity (8E1). Attach it by passing an MCU UART as <c>uart</c>; a receiver set to another baud
    /// rate or without even parity gets nothing (on the real line it sees parity or framing errors).
    /// <para>Every <see cref="Interval"/> s it sends 24 bytes: a state byte (0x55 normal, 0xAA not calibrated, 0xF0 | flags
    /// when a measurement is out of range: 0x08 voltage cycle, 0x04 current cycle, 0x02 power cycle (no load), 0x01
    /// coefficient storage), 0x5A, then big-endian 24-bit voltage coefficient and cycle, current coefficient and cycle,
    /// power coefficient and cycle, the adjustment byte (0x40 voltage, 0x20 current, 0x10 power: a new value is in), the
    /// 16-bit count of CF pulses, and the checksum, the low byte of the sum of the 21 bytes after 0x5A (the layout,
    /// flags and checksum ESPHome's cse7766 component parses). Value = coefficient / cycle: V = Vcoef/Vcycle, I =
    /// Icoef/Icycle, P = Pcoef/Pcycle; energy in Wh = CF pulses · Pcoef / 3.6e9.</para>
    /// <para>Set <see cref="Voltage"/>, <see cref="Current"/> and <see cref="PowerFactor"/>. With no power (below
    /// <see cref="NoLoadPower"/>) the state byte is 0xF2 and the power cycle 0xFFFFFF without the 0x10 adjustment bit; with
    /// no current the current cycle is 0xFFFFFF without 0x20.</para>
    /// Not in the sources read, so chosen here: the coefficients (calibration values stored in each chip: 2 300 000, 15 000
    /// and 5 000 000, so the cycles have useful resolution), the interval (50 ms; ESPHome only says several updates a
    /// second), the no-load threshold (0.5 W), and that a missing current is not flagged with 0x04 (that bit makes ESPHome
    /// drop the frame).
    /// </summary>
    public class CSE7766 : IUART
    {
        public CSE7766(IMachine machine, IUART uart = null)
        {
            this.machine = machine;
            this.uart = uart;
            lastUpdate = PartTime.Now(machine);
            Reset();
        }

        public uint BaudRate => 4800;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.Even;

        [field: Transient]
        public event Action<byte> CharReceived;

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

        public double PowerFactor
        {
            get => powerFactor;
            set
            {
                Accumulate();
                powerFactor = value;
            }
        }

        public double Power => Math.Abs(voltage * current * powerFactor);

        public int VoltageCoefficient { get; set; } = 2300000;
        public int CurrentCoefficient { get; set; } = 15000;
        public int PowerCoefficient { get; set; } = 5000000;

        public double NoLoadPower { get; set; } = 0.5;

        /// <summary>The chip has no calibration: state byte 0xAA.</summary>
        public bool Uncalibrated { get; set; }

        public double Interval { get; set; } = 0.05;

        /// <summary>CF pulses so far (the frame carries the low 16 bits).</summary>
        public long Pulses
        {
            get
            {
                Accumulate();
                return (long)Math.Floor(pulses);
            }
        }

        public int Frames { get; private set; }

        public void Reset()
        {
            Frames = 0;
            var g = ++generation;
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                SendFrame();
                PartTime.After(machine, Interval, tick);
            };
            PartTime.After(machine, Interval, tick);
        }

        public void WriteChar(byte value)
        {
            // the chip has no receive line in this mode
        }

        private void SendFrame()
        {
            var f = new byte[24];
            var state = Uncalibrated ? 0xAA : 0x55;
            var adj = 0x40;
            var vcycle = Cycle(VoltageCoefficient, Math.Abs(voltage));
            var icycle = 0xFFFFFF;
            if(Math.Abs(current) > 0)
            {
                icycle = Cycle(CurrentCoefficient, Math.Abs(current));
                adj |= 0x20;
            }
            var pcycle = 0xFFFFFF;
            if(Power >= NoLoadPower)
            {
                pcycle = Cycle(PowerCoefficient, Power);
                adj |= 0x10;
            }
            else if(!Uncalibrated)
            {
                state = 0xF2;
            }
            f[0] = (byte)state;
            f[1] = 0x5A;
            Put24(f, 2, VoltageCoefficient);
            Put24(f, 5, vcycle);
            Put24(f, 8, CurrentCoefficient);
            Put24(f, 11, icycle);
            Put24(f, 14, PowerCoefficient);
            Put24(f, 17, pcycle);
            f[20] = (byte)adj;
            var cf = Pulses & 0xFFFF;
            f[21] = (byte)(cf >> 8);
            f[22] = (byte)cf;
            var sum = 0;
            for(var i = 2; i <= 22; i++)
            {
                sum += f[i];
            }
            f[23] = (byte)sum;
            Frames++;
            if(uart != null && ((uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05) || uart.ParityBit != Parity.Even))
            {
                return;
            }
            foreach(var b in f)
            {
                CharReceived?.Invoke(b);
                uart?.WriteChar(b);
            }
        }

        private static int Cycle(int coefficient, double value) => value <= 0 ? 0xFFFFFF : (int)Math.Max(1, Math.Min(0xFFFFFF, Math.Round(coefficient / value)));

        private static void Put24(byte[] f, int i, int v)
        {
            f[i] = (byte)(v >> 16);
            f[i + 1] = (byte)(v >> 8);
            f[i + 2] = (byte)v;
        }

        private void Accumulate()
        {
            var now = PartTime.Now(machine);
            // Wh = pulses * Pcoef / 3.6e9, so pulses/s = P * 1e6 / Pcoef
            pulses += Power * 1e6 / PowerCoefficient * (now - lastUpdate);
            lastUpdate = now;
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private double voltage = 230, current, powerFactor = 1, pulses, lastUpdate;
        private int generation;
    }
}
