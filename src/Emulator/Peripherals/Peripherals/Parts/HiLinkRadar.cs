//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The serial side Hi-Link's mmWave radar modules share (the LD2410's command protocol, as the tree's
    /// <see cref="LD2410"/> implements it): command frames FD FC FB FA, a 2-byte little-endian length, the command word and
    /// its value, 04 03 02 01; the answer has the command word | 0x0100, a status word (0 success, 1 failure) and the
    /// returned data in the same framing. Outside configuration mode only enable (0x00FF) and end configuration (0x00FE)
    /// are accepted (no answer to the rest). Reports go out every <see cref="ReportInterval"/> s outside configuration
    /// mode, beginning <see cref="StartupTime"/> s after power-up or a restart. Baud-rate indexes 1..8 = 9600, 19200,
    /// 38400, 57600, 115200, 230400, 256000, 460800 (used after a restart). A receiver at another baud rate gets nothing.
    /// Subclasses give the commands and the report.
    /// </summary>
    public abstract class HiLinkRadar : IUART
    {
        protected HiLinkRadar(IMachine machine, IUART uart, int factoryBaudIndex)
        {
            this.machine = machine;
            this.uart = uart;
            this.factoryBaudIndex = factoryBaudIndex;
            baudIndex = pendingBaudIndex = factoryBaudIndex;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
        }

        /// <summary>The line rate; setting it stands for a module whose rate was changed before (kept in its flash).</summary>
        public uint BaudRate
        {
            get => Bauds[baudIndex];
            set
            {
                var index = Array.LastIndexOf(Bauds, value);
                if(index < 1)
                {
                    throw new RecoverableException($"{GetType().Name}: {value} is not one of the module's baud rates");
                }
                baudIndex = pendingBaudIndex = index;
            }
        }
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public double ReportInterval { get; set; } = 0.1;
        public double StartupTime { get; set; } = 0.5;
        public double AckLatency { get; set; } = 0.002;

        public bool ConfigMode { get; protected set; }
        public int Frames { get; protected set; }
        public int Commands { get; private set; }

        public virtual void Reset()
        {
            rx.Clear();
            ConfigMode = false;
            Frames = 0;
            Commands = 0;
            Start(StartupTime);
        }

        public void WriteChar(byte value)
        {
            if(!running)
            {
                return;
            }
            rx.Add(value);
            if(rx.Count <= 4)
            {
                if(value != Header[rx.Count - 1])
                {
                    rx.Clear();
                    if(value == Header[0])
                    {
                        rx.Add(value);
                    }
                }
                return;
            }
            if(rx.Count < 6)
            {
                return;
            }
            var length = rx[4] | (rx[5] << 8);
            if(length < 2 || length > 100)
            {
                rx.Clear();
                return;
            }
            if(rx.Count < 10 + length)
            {
                return;
            }
            var f = rx.ToArray();
            rx.Clear();
            if(f[6 + length] != 0x04 || f[7 + length] != 0x03 || f[8 + length] != 0x02 || f[9 + length] != 0x01)
            {
                this.Log(LogLevel.Warning, "{0}: command frame without its end", GetType().Name);
                return;
            }
            var word = f[6] | (f[7] << 8);
            var value2 = new byte[length - 2];
            Array.Copy(f, 8, value2, 0, length - 2);
            if(!ConfigMode && word != 0x00FF && word != 0x00FE)
            {
                return;
            }
            Commands++;
            Command(word, value2);
        }

        /// <summary>Handle one command (the value is the bytes after the command word).</summary>
        protected abstract void Command(int word, byte[] value);

        /// <summary>Measure and send one report (outside configuration mode).</summary>
        protected abstract void Report();

        /// <summary>Called at a restart, before the reports begin again.</summary>
        protected virtual void ApplyPending()
        {
            baudIndex = pendingBaudIndex;
        }

        protected bool SetBaudIndex(int index)
        {
            if(index < 1 || index > 8)
            {
                return false;
            }
            pendingBaudIndex = index;
            return true;
        }

        protected void FactoryBaud()
        {
            pendingBaudIndex = factoryBaudIndex;
        }

        protected void Restart(double delay)
        {
            PartTime.After(machine, delay, () =>
            {
                ApplyPending();
                Reset();
            });
        }

        protected static int U16(byte[] d, int i) => i + 1 < d.Length ? d[i] | (d[i + 1] << 8) : 0;

        protected static int U32(byte[] d, int i) => i + 3 < d.Length ? d[i] | (d[i + 1] << 8) | (d[i + 2] << 16) | (d[i + 3] << 24) : 0;

        protected void Ack(int word, int status, params byte[] values)
        {
            var body = new List<byte> { (byte)word, (byte)((word >> 8) | 0x01), (byte)status, 0x00 };
            body.AddRange(values);
            Send(Frame(Header, body, CommandEnd), AckLatency);
        }

        protected static byte[] Frame(byte[] head, List<byte> body, byte[] end)
        {
            var f = new List<byte>(head);
            f.Add((byte)body.Count);
            f.Add((byte)(body.Count >> 8));
            f.AddRange(body);
            f.AddRange(end);
            return f.ToArray();
        }

        protected void Send(byte[] bytes, double delay)
        {
            Action go = () =>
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
            };
            if(delay <= 0)
            {
                go();
            }
            else
            {
                PartTime.After(machine, delay, go);
            }
        }

        private void Start(double delay)
        {
            var g = ++generation;
            running = false;
            PartTime.After(machine, delay, () =>
            {
                if(g != generation)
                {
                    return;
                }
                running = true;
                Action tick = null;
                tick = () =>
                {
                    if(g != generation)
                    {
                        return;
                    }
                    if(!ConfigMode)
                    {
                        Report();
                    }
                    PartTime.After(machine, ReportInterval, tick);
                };
                tick();
            });
        }

        protected static readonly byte[] Header = { 0xFD, 0xFC, 0xFB, 0xFA };
        protected static readonly byte[] CommandEnd = { 0x04, 0x03, 0x02, 0x01 };
        private static readonly uint[] Bauds = { 256000, 9600, 19200, 38400, 57600, 115200, 230400, 256000, 460800 };

        protected readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> rx = new List<byte>();
        private readonly int factoryBaudIndex;
        private int baudIndex, pendingBaudIndex;
        private bool running;
        private int generation;
    }
}
