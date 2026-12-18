//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Text;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TOF10120 laser time-of-flight ranging module (Sharp SPAD sensor, 100-1800 mm), UART 9600 8N1 and I2C at the same
    /// time. Attach the UART with <c>uart</c> and/or register the part on the I2C bus (default 0x52; the data sheet's slave
    /// ID 164 = 0xA4 is the 8-bit form).
    /// <para>UART commands (data sheet 2.4): r1# offset "D=xx", r2# send interval "T=xxxx" (ms, default 100), r3# distance
    /// mode "M=x" (0 filtered, 1 real-time), r4# maximum distance "Max=x", r5# sending mode "S=x" (0 active over UART,
    /// 1 passive: UART on request / I2C), r6# distance "L=xxxx" (only in passive mode), r7# I2C ID "I=xxx", r8# xtalk
    /// "X=xxx"; s1+xx# / s1-xx# offset, s2-xxxx# interval 10..9999, s3-x#, s4-xxxx# maximum (100..2000, 0 = no limit),
    /// s5-x#, s7-xxx# I2C ID 1..254, s8-x# calibration; set commands answer "ok" or "fail". In active mode the distance goes
    /// out every interval.</para>
    /// <para>I2C: register 0x00, two bytes, the distance in mm, high byte first (ESPHome's tof10120 component and the common
    /// Arduino example read it so); 2000 when nothing is in range (ESPHome treats 2000 as out of range).</para>
    /// Sources: TOF10120 data sheet (range, 9600 8N1, every command and answer format, defaults, ranging time 30 ms max);
    /// ESPHome tof10120 (register 0x00, two bytes, 2000 = out of range, address 0x52); an Electroniclinic article with the
    /// common vendor example (address 82, register 0x00, high byte first).
    /// Not in the sources, so chosen here: the text of an active report ("xxxmm" + CR LF), CR LF after every answer, the
    /// answer to a malformed command ("fail"), the filtered and real-time distances being the same, a set maximum
    /// distance clipping the reading to it, calibration (s8) answering offset 0 / xtalk 0, the I2C ID kept but the bus
    /// address not moved at run time (register the part at the new address after a restart).
    /// </summary>
    public class TOF10120 : IUART, II2CPeripheral
    {
        public TOF10120(IMachine machine, IUART uart = null)
        {
            this.machine = machine;
            this.uart = uart;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Reset();
        }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        /// <summary>Target distance, mm (0 or beyond <see cref="MaxRange"/>: nothing in range).</summary>
        public int Distance { get; set; } = 500;
        public int MaxRange { get; set; } = 1800;

        public int Offset { get; private set; }
        public int Interval { get; private set; } = 100;
        public int DistanceMode { get; private set; }
        public int MaxDistance { get; private set; }
        public int SendMode { get; private set; }
        public int SlaveId { get; private set; } = 164;
        public int Reports { get; private set; }

        public void Reset()
        {
            cmd.Clear();
            reg = 0;
            Reports = 0;
            var g = ++generation;
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                if(SendMode == 0)
                {
                    Reports++;
                    Send($"{Reading()}mm\r\n");
                }
                PartTime.After(machine, Interval / 1000.0, tick);
            };
            PartTime.After(machine, Interval / 1000.0, tick);
        }

        /// <summary>The distance the module reports, mm.</summary>
        public int Reading()
        {
            if(Distance <= 0 || Distance > MaxRange)
            {
                return 2000;
            }
            var d = Math.Max(0, Distance + Offset);
            if(MaxDistance > 0 && d > MaxDistance)
            {
                d = MaxDistance;
            }
            return d;
        }

        public void WriteChar(byte value)
        {
            var c = (char)value;
            if(c == 'r' || c == 's')
            {
                cmd.Clear();
            }
            if(cmd.Length > 16)
            {
                cmd.Clear();
            }
            cmd.Append(c);
            if(c == '#')
            {
                var text = cmd.ToString();
                cmd.Clear();
                Execute(text);
            }
        }

        private void Execute(string text)
        {
            if(text.Length < 3)
            {
                return;
            }
            var n = text[1];
            if(text[0] == 'r' && text.Length == 3)
            {
                switch(n)
                {
                case '1': Answer($"D={Math.Abs(Offset):00}"); break;
                case '2': Answer($"T={Interval}"); break;
                case '3': Answer($"M={DistanceMode}"); break;
                case '4': Answer($"Max={MaxDistance}"); break;
                case '5': Answer($"S={SendMode}"); break;
                case '6':
                    if(SendMode == 1)
                    {
                        Answer($"L={Reading()}");
                    }
                    break;
                case '7': Answer($"I={SlaveId}"); break;
                case '8': Answer("X=0"); break;
                }
                return;
            }
            if(text[0] != 's' || text.Length < 5)
            {
                Answer("fail");
                return;
            }
            var sign = text[2];
            var ok = int.TryParse(text.Substring(3, text.Length - 4), out var v);
            if(n == '1')
            {
                ok &= (sign == '+' || sign == '-') && v >= 0 && v <= 99;
                if(ok)
                {
                    Offset = sign == '-' ? -v : v;
                }
            }
            else
            {
                ok &= sign == '-';
                switch(n)
                {
                case '2': ok &= v >= 10 && v <= 9999; if(ok) Interval = v; break;
                case '3': ok &= v == 0 || v == 1; if(ok) DistanceMode = v; break;
                case '4': ok &= v == 0 || (v >= 100 && v <= 2000); if(ok) MaxDistance = v; break;
                case '5': ok &= v == 0 || v == 1; if(ok) SendMode = v; break;
                case '7': ok &= v >= 1 && v <= 254; if(ok) SlaveId = v; break;
                case '8':
                    ok &= v == 0 || v == 1;
                    if(ok)
                    {
                        Answer(v == 0 ? "offset 0" : "xtalk 0");
                        return;
                    }
                    break;
                default: ok = false; break;
                }
            }
            Answer(ok ? "ok" : "fail");
        }

        private void Answer(string text)
        {
            PartTime.After(machine, 0.002, () => Send(text + "\r\n"));
        }

        private void Send(string text)
        {
            if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
            {
                return;
            }
            foreach(var ch in text)
            {
                CharReceived?.Invoke((byte)ch);
                uart?.WriteChar((byte)ch);
            }
        }

        // I2C
        public void Write(byte[] data)
        {
            if(data.Length > 0)
            {
                reg = data[0];
                if(data.Length > 1)
                {
                    this.Log(LogLevel.Warning, "TOF10120: I2C register writes are not modelled");
                }
            }
        }

        public byte[] Read(int count = 1)
        {
            var d = Reading();
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                var a = reg + i;
                r[i] = a == 0 ? (byte)(d >> 8) : a == 1 ? (byte)d : (byte)0;
            }
            reg += count;
            return r;
        }

        public void FinishTransmission()
        {
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly StringBuilder cmd = new StringBuilder();
        private int reg, generation;
    }
}
