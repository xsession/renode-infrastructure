//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Common part of the Benewake single-point lidars (<see cref="TFLuna"/>, <see cref="TFminiS"/>): the UART
    /// protocol of their product manuals. Data frame (9-byte/cm, the default): 59 59 Dist_L Dist_H Amp_L Amp_H
    /// Temp_L Temp_H CS, temperature C = Temp / 8 - 256, CS = low byte of the sum of bytes 0..7; also 9-byte/mm
    /// (format 6) and the PIX string "X.YZ\r\n" in metres (format 2). Frames go out at the frame rate (100 Hz by
    /// default; 0 = trigger mode, one frame per trigger command). Commands are 5A Len ID payload CS (CS = low byte
    /// of the sum of the bytes before it, multi-byte values little-endian); the answers are listed in each part.
    /// Settings take effect at once; save (ID 11) keeps them for the next soft reset (ID 02) or power-up, restore
    /// (ID 10) brings back the factory settings. The UART starts at <c>baud</c> (115200); ID 06 changes it.
    /// While the MCU UART runs at another baud rate nothing is delivered. In I2C mode the UART is silent.
    /// <see cref="Distance"/> (cm), <see cref="Amplitude"/> and <see cref="Temperature"/> (C) are the scene; when
    /// the amplitude is below the threshold the part reports its dummy distance.
    /// </summary>
    public abstract class BenewakeLidar : IUART, II2CPeripheral
    {
        protected BenewakeLidar(IMachine machine, IUART uart, bool i2c, uint baud)
        {
            this.machine = machine;
            this.uart = uart;
            I2CMode = i2c;
            pinI2C = i2c;
            defaultBaud = baud;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
        }

        public uint BaudRate => (uint)current.Baud;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        /// <summary>Distance to the target in cm.</summary>
        public double Distance { get; set; } = 150;
        /// <summary>Signal strength (0..65535; 65535 = overexposure).</summary>
        public int Amplitude { get; set; } = 1200;
        public double Temperature { get; set; } = 32.0;

        public bool I2CMode { get; protected set; }
        public int FramesSent { get; private set; }
        public int Commands { get; private set; }
        public int FrameRate => current.FrameRate;
        public int OutputFormat => current.Format;
        public bool OutputEnabled => current.Enable;
        public int I2CAddress => current.I2CAddress;
        public int Baud => current.Baud;

        public virtual void Reset()
        {
            saved = Factory();
            PowerUp();
            FramesSent = 0;
            Commands = 0;
        }

        public void WriteChar(byte value)
        {
            if(I2CMode)
            {
                return;
            }
            Feed(value, false);
        }

        public virtual void Write(byte[] data)
        {
            // I2C: the command frames of the UART protocol (TFmini-S); TF-Luna overrides this with registers
            foreach(var b in data)
            {
                Feed(b, true);
            }
        }

        public virtual byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = i2cOut.Count > 0 ? i2cOut.Dequeue() : (byte)0;
            }
            return r;
        }

        public virtual void FinishTransmission()
        {
        }

        protected class Settings
        {
            public int FrameRate = 100;
            public int Format = 1;
            public int Baud = 115200;
            public bool Enable = true;
            public bool ChecksumCheck;
            public int I2CAddress = 0x10;
            public int AmpThreshold = 10;   // x10
            public int DummyDist;
            public int MinDist;
            public int MaxDist = 800;
            public bool Silence;
            public int LowPower;
            public bool I2C;
            public Settings Copy() => (Settings)MemberwiseClone();
        }

        protected abstract Settings Factory();
        protected abstract byte[] Version { get; }   // revision, minor, major (answer bytes 3..5)

        /// <summary>Handles one command; returns the answer payload (bytes after ID) or null for no answer.</summary>
        protected virtual byte[] Command(byte id, byte[] p, out bool handled)
        {
            handled = true;
            switch(id)
            {
            case 0x01:
                return Version;
            case 0x02:
                pendingReset = true;
                return new byte[] { 0 };
            case 0x03:
                if(p.Length >= 2)
                {
                    current.FrameRate = p[0] | (p[1] << 8);
                    Restart();
                }
                return new[] { (byte)current.FrameRate, (byte)(current.FrameRate >> 8) };
            case 0x04:
                if(current.FrameRate == 0)
                {
                    triggered = true;
                }
                return null;
            case 0x05:
                if(p.Length >= 1)
                {
                    current.Format = p[0];
                }
                return new[] { (byte)current.Format };
            case 0x06:
                if(p.Length >= 4)
                {
                    var b = p[0] | (p[1] << 8) | (p[2] << 16) | (p[3] << 24);
                    if(b >= 9600 && b <= 921600)
                    {
                        pendingBaud = b;
                    }
                }
                var nb = pendingBaud != 0 ? pendingBaud : current.Baud;
                return new[] { (byte)nb, (byte)(nb >> 8), (byte)(nb >> 16), (byte)(nb >> 24) };
            case 0x07:
                if(p.Length >= 1)
                {
                    current.Enable = p[0] != 0;
                    Restart();
                }
                return new[] { (byte)(current.Enable ? 1 : 0) };
            case 0x0B:
                if(p.Length >= 1)
                {
                    current.I2CAddress = p[0];
                    this.Log(LogLevel.Info, "I2C address set to 0x{0:X2} (the platform registration keeps its address)", p[0]);
                }
                return new[] { (byte)current.I2CAddress };
            case 0x10:
                saved = Factory();
                current = saved.Copy();
                Restart();
                return new byte[] { 0 };
            case 0x11:
                saved = current.Copy();
                return new byte[] { 0 };
            case 0x22:
                if(p.Length >= 3)
                {
                    current.AmpThreshold = p[0];
                    current.DummyDist = p[1] | (p[2] << 8);
                }
                return new[] { (byte)current.AmpThreshold, (byte)current.DummyDist, (byte)(current.DummyDist >> 8) };
            case 0x35:
                if(p.Length >= 2)
                {
                    current.LowPower = p[0] | (p[1] << 8);
                    Restart();
                }
                return new[] { (byte)current.LowPower, (byte)(current.LowPower >> 8) };
            default:
                handled = false;
                return null;
            }
        }

        protected virtual void PowerUp()
        {
            current = saved.Copy();
            I2CMode = pinI2C || current.I2C;
            rx.Clear();
            i2cOut.Clear();
            pendingBaud = 0;
            pendingReset = false;
            bootTime = PartTime.Now(machine);
            Restart();
        }

        /// <summary>
        /// The distance the part reports in cm (or mm), after the amplitude threshold (dummy distance), the
        /// part's abnormal-value codes and the distance limits; silent: out of the limits with silence on.
        /// </summary>
        protected int ReportedDistance(bool mm, out bool silent)
        {
            silent = false;
            var code = AbnormalDistance();
            if(code.HasValue)
            {
                return code.Value;
            }
            if(Amplitude < current.AmpThreshold * 10)
            {
                return current.DummyDist;
            }
            var d = Distance;
            if(d < current.MinDist || d > current.MaxDist)
            {
                silent = current.Silence;
                d = Math.Max(current.MinDist, Math.Min(current.MaxDist, d));
            }
            return (int)Math.Round(mm ? d * 10 : d);
        }

        /// <summary>A code the part sends instead of the distance (e.g. TFmini-S -2 on saturation), or null.</summary>
        protected virtual int? AbnormalDistance() => null;

        protected int RawTemperature => (int)Math.Round((Temperature + 256) * 8);

        protected int TimestampMs => (int)Math.Round((PartTime.Now(machine) - bootTime) * 1000);

        protected byte[] DataFrame(bool mm, out bool silent)
        {
            var d = ReportedDistance(mm, out silent) & 0xFFFF;
            var a = Math.Max(0, Math.Min(0xFFFF, Amplitude));
            var t = RawTemperature;
            var f = new byte[] { 0x59, 0x59, (byte)d, (byte)(d >> 8), (byte)a, (byte)(a >> 8), (byte)t, (byte)(t >> 8), 0 };
            f[8] = Sum(f, 8);
            return f;
        }

        protected void Restart()
        {
            var g = ++generation;
            if(I2CMode || !current.Enable)
            {
                return;
            }
            var rate = current.LowPower > 0 ? current.LowPower : current.FrameRate;
            if(rate <= 0)
            {
                return;
            }
            var period = 1.0 / rate;
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                Measure();
                PartTime.After(machine, period, tick);
            };
            PartTime.After(machine, period, tick);
        }

        private void Measure()
        {
            byte[] f;
            bool silent;
            if(current.Format == 2)
            {
                var d = ReportedDistance(false, out silent);
                f = Encoding.ASCII.GetBytes((d / 100.0).ToString("0.00", CultureInfo.InvariantCulture) + "\r\n");
            }
            else
            {
                f = DataFrame(current.Format == 6, out silent);
            }
            if(!silent)
            {
                FramesSent++;
                SendUart(f);
            }
        }

        private void Feed(byte value, bool viaI2C)
        {
            if(rx.Count == 0 && value != 0x5A)
            {
                return;
            }
            rx.Add(value);
            if(rx.Count < 2)
            {
                return;
            }
            var len = rx[1];
            if(len < 4)
            {
                rx.Clear();
                return;
            }
            if(rx.Count < len)
            {
                return;
            }
            var f = rx.ToArray();
            rx.Clear();
            if(current.ChecksumCheck && Sum(f, len - 1) != f[len - 1])
            {
                this.Log(LogLevel.Warning, "bad checksum in command {0:X2}", f[2]);
                return;
            }
            Commands++;
            var p = new byte[len - 4];
            Array.Copy(f, 3, p, 0, p.Length);
            var id = f[2];
            var answer = Command(id, p, out var handled);
            if(!handled)
            {
                this.Log(LogLevel.Warning, "unknown command {0:X2}", id);
                return;
            }
            if(answer != null)
            {
                var a = new byte[answer.Length + 4];
                a[0] = 0x5A;
                a[1] = (byte)a.Length;
                a[2] = id;
                Array.Copy(answer, 0, a, 3, answer.Length);
                a[a.Length - 1] = Sum(a, a.Length - 1);
                Send(a, viaI2C);
            }
            if(triggered || ExtraFrame)
            {
                triggered = false;
                ExtraFrame = false;
                Send(DataFrame(current.Format == 6 || pendingMm, out var silent), viaI2C);
                pendingMm = false;
            }
            if(pendingBaud != 0)
            {
                // the answer still goes out at the old rate
                current.Baud = pendingBaud;
                pendingBaud = 0;
            }
            if(pendingReset)
            {
                PowerUp();
            }
        }

        protected bool ExtraFrame;
        protected bool pendingMm;

        private void Send(byte[] f, bool viaI2C)
        {
            if(viaI2C)
            {
                i2cOut.Clear();
                foreach(var b in f)
                {
                    i2cOut.Enqueue(b);
                }
            }
            else
            {
                SendUart(f);
            }
        }

        private void SendUart(byte[] f)
        {
            if(I2CMode)
            {
                return;
            }
            // a receiver at another baud rate sees garbage: nothing is delivered
            if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - current.Baud) > current.Baud * 0.05)
            {
                return;
            }
            foreach(var b in f)
            {
                CharReceived?.Invoke(b);
                uart?.WriteChar(b);
            }
        }

        protected static byte Sum(byte[] f, int count)
        {
            byte s = 0;
            for(var i = 0; i < count; i++)
            {
                s += f[i];
            }
            return s;
        }

        protected readonly IMachine machine;
        protected readonly uint defaultBaud;
        private readonly bool pinI2C;
        protected Settings current = new Settings();
        protected Settings saved = new Settings();
        private readonly IUART uart;
        private readonly List<byte> rx = new List<byte>();
        private readonly Queue<byte> i2cOut = new Queue<byte>();
        private int generation, pendingBaud;
        private bool pendingReset, triggered;
        private double bootTime;
    }
}
