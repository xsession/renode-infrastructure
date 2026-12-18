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
    /// DFRobot C4001 24 GHz mmWave presence / motion radar (SEN0609 25 m, SEN0610 12 m), as the DFRobot_C4001 library
    /// drives it. The board's switch selects UART (9600 8N1, <c>uart</c>) or I2C (<c>i2c: true</c>, at 0x2A or 0x2B).
    /// <para>UART: text commands (sensorStart, sensorStop, saveConfig, resetCfg, resetSystem, setRunApp 0|1,
    /// setSensitivity trig keep (255 = unchanged), setLatency trig_s keep_s, setRange min_m max_m, setTrigRange m,
    /// setThrFactor n, setGpioMode 1 polarity, setPwm p1 p2 t, setMicroMotion 0|1, and the getters getSensitivity,
    /// getLatency, getRange, getTrigRange, getThrFactor, getGpioMode 1, getPwm, getMicroMotion). Each command is echoed;
    /// a getter's values follow as "Response v1 v2 ..." in the units the setters take. While started the module streams
    /// "$DFHPD,p, , , *" (presence mode, p = 1 present) or "$DFDMD,n,0,range_m,speed_m/s,energy, , *" (speed mode).</para>
    /// <para>I2C registers: 0x00 status (bit 0 running, bit 1 mode (1 speed), bit 7 initialised), 0x01 control (0x55 start,
    /// 0x33 stop, 0xCC reset), 0x02 control (0x5C save, 0xAA restore the factory settings, 0x3B change mode), 0x03 version.
    /// Presence mode: 0x10 result (bit 0 presence), 0x20 trigger and 0x21 hold sensitivity (0..9), 0x22 trigger delay
    /// (10 ms), 0x23..0x24 hold time (0.5 s), 0x25..0x2A minimum, maximum and trigger range (cm). Speed mode: 0x10 number
    /// of targets, 0x11..0x12 range (cm), 0x13..0x14 speed (cm/s, signed), 0x15..0x16 energy, 0x20..0x21 threshold factor,
    /// 0x22..0x25 minimum and maximum range (cm, the same setting as the presence bank's), 0x26 micro-motion detection. 16-bit values little-endian; the register
    /// address auto-increments.</para>
    /// <see cref="Out"/> is the OUT pin (presence; polarity from setGpioMode, 1 = high when present).
    /// Sources: DFRobot_C4001 library (DFRobot_C4001.h/.cpp: command strings, the reply parsing - "sensorStop" waited
    /// for, "Res..." followed by space-separated numbers, $DFHPD presence at the 8th character, $DFDMD fields 1, 3, 4, 5;
    /// I2C register map, bit layout, control values, scalings, value limits), its Python driver (the same fields, energy
    /// an integer), DFRobot's SEN0610 wiki (9600 baud, I2C 0x2A/0x2B, 12 m, the OUT polarity default).
    /// Not in the sources, so chosen here: the stream period (0.1 s) and the exact text of the $ lines beyond the fields the
    /// library reads, the "Done" line after each command, the end of a command (CR, LF or 20 ms without a byte - the
    /// library sends no terminator), factory values (range 0.3-12 m, trigger range 6 m, sensitivities 7, trigger delay
    /// 0.1 s, hold 2 s, threshold 10, PWM 0/100/10, version 1), commands accepted while running, the integer value of a
    /// single target's energy, no stream in I2C mode.
    /// </summary>
    public class C4001 : IUART, II2CPeripheral
    {
        public C4001(IMachine machine, IUART uart = null, bool i2c = false, int maxRange = 1200)
        {
            this.machine = machine;
            this.uart = uart;
            I2CMode = i2c;
            factoryMax = maxRange;
            Out = new GPIO();
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            saved = Factory();
            Reset();
        }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public GPIO Out { get; }
        public bool I2CMode { get; }
        public double StreamPeriod { get; set; } = 0.1;

        // the scene: one target (the module reports the strongest one)
        public bool Present { get => present; set { present = value; UpdateOut(); } }
        /// <summary>Target distance, m.</summary>
        public double Range { get; set; } = 1.5;
        /// <summary>Target speed, m/s (positive: going away).</summary>
        public double Speed { get; set; }
        public int Energy { get; set; } = 1000;

        public bool Running { get; private set; }
        public bool SpeedMode => cfg.SpeedMode;
        public int TrigSensitivity => cfg.TrigSens;
        public int KeepSensitivity => cfg.KeepSens;
        public int MinRange => cfg.MinRange;
        public int MaxRange => cfg.MaxRange;
        public int TrigRange => cfg.TrigRange;
        public int Lines { get; private set; }
        public int Commands { get; private set; }

        public void Reset()
        {
            line.Clear();
            cfg = saved.Copy();
            Running = true;
            Lines = 0;
            Commands = 0;
            reg = 0;
            UpdateOut();
            var g = ++generation;
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                if(Running && !I2CMode)
                {
                    Stream();
                }
                PartTime.After(machine, StreamPeriod, tick);
            };
            PartTime.After(machine, StreamPeriod, tick);
        }

        // ---- UART ----
        public void WriteChar(byte value)
        {
            if(I2CMode)
            {
                return;
            }
            if(value == '\r' || value == '\n')
            {
                EndLine();
                return;
            }
            line.Append((char)value);
            var g = ++lineGeneration;
            PartTime.After(machine, 0.02, () =>
            {
                if(g == lineGeneration)
                {
                    EndLine();
                }
            });
        }

        private void EndLine()
        {
            lineGeneration++;
            var text = line.ToString().Trim();
            line.Clear();
            if(text.Length == 0)
            {
                return;
            }
            Commands++;
            var words = text.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            var p = new double[words.Length - 1];
            for(var i = 1; i < words.Length; i++)
            {
                double.TryParse(words[i], NumberStyles.Float, CultureInfo.InvariantCulture, out p[i - 1]);
            }
            string response = null;
            var ok = true;
            switch(words[0])
            {
            case "sensorStart": Running = true; break;
            case "sensorStop": Running = false; break;
            case "saveConfig": saved = cfg.Copy(); break;
            case "resetCfg": cfg = Factory(); saved = cfg.Copy(); break;
            case "resetSystem":
                Send(text + "\r\nDone\r\n");
                PartTime.After(machine, 0.05, Reset);
                return;
            case "setRunApp":
                ok = p.Length >= 1 && (p[0] == 0 || p[0] == 1);
                if(ok)
                {
                    cfg.SpeedMode = p[0] == 1;
                }
                break;
            case "setSensitivity":
                ok = p.Length >= 2;
                if(ok)
                {
                    if(p[0] != 255) cfg.TrigSens = (int)p[0];
                    if(p[1] != 255) cfg.KeepSens = (int)p[1];
                }
                break;
            case "getSensitivity": response = $"{cfg.TrigSens} {cfg.KeepSens}"; break;
            case "setLatency":
                ok = p.Length >= 2;
                if(ok)
                {
                    cfg.TrigDelay = (int)Math.Round(p[0] * 100);
                    cfg.KeepTime = (int)Math.Round(p[1] * 2);
                }
                break;
            case "getLatency": response = F(cfg.TrigDelay / 100.0) + " " + F(cfg.KeepTime / 2.0); break;
            case "setRange":
                ok = p.Length >= 2;
                if(ok)
                {
                    cfg.MinRange = (int)Math.Round(p[0] * 100);
                    cfg.MaxRange = (int)Math.Round(p[1] * 100);
                }
                break;
            case "getRange": response = F(cfg.MinRange / 100.0) + " " + F(cfg.MaxRange / 100.0); break;
            case "setTrigRange":
                ok = p.Length >= 1;
                if(ok)
                {
                    cfg.TrigRange = (int)Math.Round(p[0] * 100);
                }
                break;
            case "getTrigRange": response = F(cfg.TrigRange / 100.0); break;
            case "setThrFactor":
                ok = p.Length >= 1;
                if(ok)
                {
                    cfg.Threshold = (int)p[0];
                }
                break;
            case "getThrFactor": response = $"{cfg.Threshold}"; break;
            case "setGpioMode":
                ok = p.Length >= 2 && p[0] == 1;
                if(ok)
                {
                    cfg.Polarity = p[1] != 0;
                    UpdateOut();
                }
                break;
            case "getGpioMode": response = $"1 {(cfg.Polarity ? 1 : 0)}"; break;
            case "setPwm":
                ok = p.Length >= 3;
                if(ok)
                {
                    cfg.Pwm1 = (int)p[0];
                    cfg.Pwm2 = (int)p[1];
                    cfg.PwmTime = (int)p[2];
                }
                break;
            case "getPwm": response = $"{cfg.Pwm1} {cfg.Pwm2} {cfg.PwmTime}"; break;
            case "setMicroMotion":
                ok = p.Length >= 1;
                if(ok)
                {
                    cfg.MicroMotion = p[0] != 0;
                }
                break;
            case "getMicroMotion": response = cfg.MicroMotion ? "1" : "0"; break;
            default:
                ok = false;
                break;
            }
            UpdateOut();
            Send(text + "\r\n" + (response != null ? "Response " + response + "\r\n" : "") + (ok ? "Done\r\n" : "Error\r\n"));
        }

        private static string F(double v) => v.ToString("0.0##", CultureInfo.InvariantCulture);

        private void Stream()
        {
            Lines++;
            var detected = Detected();
            if(!cfg.SpeedMode)
            {
                Send($"$DFHPD,{(detected ? 1 : 0)}, , , *\r\n");
            }
            else if(detected)
            {
                Send(string.Format(CultureInfo.InvariantCulture, "$DFDMD,1,0,{0:0.00},{1:0.00},{2}, , *\r\n", Range, Speed, Energy));
            }
            else
            {
                Send("$DFDMD,0,0,0.00,0.00,0, , *\r\n");
            }
        }

        private bool Detected()
        {
            if(!present || !Running)
            {
                return false;
            }
            var cm = Range * 100;
            return cm >= cfg.MinRange && cm <= cfg.MaxRange;
        }

        private void UpdateOut()
        {
            if(cfg == null)
            {
                return;
            }
            Out.Set(Detected() == cfg.Polarity);
        }

        private void Send(string text)
        {
            if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
            {
                return;
            }
            foreach(var c in text)
            {
                CharReceived?.Invoke((byte)c);
                uart?.WriteChar((byte)c);
            }
        }

        // ---- I2C ----
        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            reg = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(reg++, data[i]);
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister(reg++);
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private byte ReadRegister(int a)
        {
            var detected = Detected();
            switch(a)
            {
            case 0x00: return (byte)((Running ? 1 : 0) | (cfg.SpeedMode ? 2 : 0) | 0x80);
            case 0x03: return 1;
            }
            if(!cfg.SpeedMode)
            {
                switch(a)
                {
                case 0x10: return (byte)(detected ? 1 : 0);
                case 0x20: return (byte)cfg.TrigSens;
                case 0x21: return (byte)cfg.KeepSens;
                case 0x22: return (byte)cfg.TrigDelay;
                case 0x23: return (byte)cfg.KeepTime;
                case 0x24: return (byte)(cfg.KeepTime >> 8);
                case 0x25: return (byte)cfg.MinRange;
                case 0x26: return (byte)(cfg.MinRange >> 8);
                case 0x27: return (byte)cfg.MaxRange;
                case 0x28: return (byte)(cfg.MaxRange >> 8);
                case 0x29: return (byte)cfg.TrigRange;
                case 0x2A: return (byte)(cfg.TrigRange >> 8);
                }
                return 0;
            }
            var range = detected ? (int)Math.Round(Range * 100) : 0;
            var speed = detected ? (int)Math.Round(Speed * 100) : 0;
            var energy = detected ? Math.Max(0, Math.Min(0xFFFF, Energy)) : 0;
            switch(a)
            {
            case 0x10: return (byte)(detected ? 1 : 0);
            case 0x11: return (byte)range;
            case 0x12: return (byte)(range >> 8);
            case 0x13: return (byte)speed;
            case 0x14: return (byte)(speed >> 8);
            case 0x15: return (byte)energy;
            case 0x16: return (byte)(energy >> 8);
            case 0x20: return (byte)cfg.Threshold;
            case 0x21: return (byte)(cfg.Threshold >> 8);
            case 0x22: return (byte)cfg.MinRange;
            case 0x23: return (byte)(cfg.MinRange >> 8);
            case 0x24: return (byte)cfg.MaxRange;
            case 0x25: return (byte)(cfg.MaxRange >> 8);
            case 0x26: return (byte)(cfg.MicroMotion ? 1 : 0);
            }
            return 0;
        }

        private void WriteRegister(int a, byte v)
        {
            int Lo(int old) => (old & 0xFF00) | v;
            int Hi(int old) => (old & 0xFF) | (v << 8);
            switch(a)
            {
            case 0x01:
                if(v == 0x55) Running = true;
                else if(v == 0x33) Running = false;
                else if(v == 0xCC) PartTime.After(machine, 0.05, Reset);
                UpdateOut();
                return;
            case 0x02:
                if(v == 0x5C) saved = cfg.Copy();
                else if(v == 0xAA) { cfg = Factory(); saved = cfg.Copy(); }
                else if(v == 0x3B) cfg.SpeedMode = !cfg.SpeedMode;
                UpdateOut();
                return;
            }
            if(!cfg.SpeedMode)
            {
                switch(a)
                {
                case 0x20: cfg.TrigSens = v; break;
                case 0x21: cfg.KeepSens = v; break;
                case 0x22: cfg.TrigDelay = v; break;
                case 0x23: cfg.KeepTime = Lo(cfg.KeepTime); break;
                case 0x24: cfg.KeepTime = Hi(cfg.KeepTime); break;
                case 0x25: cfg.MinRange = Lo(cfg.MinRange); break;
                case 0x26: cfg.MinRange = Hi(cfg.MinRange); break;
                case 0x27: cfg.MaxRange = Lo(cfg.MaxRange); break;
                case 0x28: cfg.MaxRange = Hi(cfg.MaxRange); break;
                case 0x29: cfg.TrigRange = Lo(cfg.TrigRange); break;
                case 0x2A: cfg.TrigRange = Hi(cfg.TrigRange); break;
                default: this.Log(LogLevel.Warning, "C4001: write to register 0x{0:X2}", a); break;
                }
            }
            else
            {
                switch(a)
                {
                case 0x20: cfg.Threshold = Lo(cfg.Threshold); break;
                case 0x21: cfg.Threshold = Hi(cfg.Threshold); break;
                case 0x22: cfg.MinRange = Lo(cfg.MinRange); break;
                case 0x23: cfg.MinRange = Hi(cfg.MinRange); break;
                case 0x24: cfg.MaxRange = Lo(cfg.MaxRange); break;
                case 0x25: cfg.MaxRange = Hi(cfg.MaxRange); break;
                case 0x26: cfg.MicroMotion = v != 0; break;
                default: this.Log(LogLevel.Warning, "C4001: write to register 0x{0:X2}", a); break;
                }
            }
            UpdateOut();
        }

        private class Config
        {
            public bool SpeedMode;
            public int TrigSens = 7, KeepSens = 7, TrigDelay = 10, KeepTime = 4;
            public int MinRange = 30, MaxRange = 1200, TrigRange = 600;
            public int Threshold = 10;
            public bool MicroMotion = true, Polarity = true;
            public int Pwm1 = 0, Pwm2 = 100, PwmTime = 10;
            public Config Copy() => (Config)MemberwiseClone();
        }

        private Config Factory()
        {
            return new Config { MaxRange = factoryMax, TrigRange = Math.Min(600, factoryMax) };
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly StringBuilder line = new StringBuilder();
        private readonly int factoryMax;
        private Config cfg, saved;
        private bool present;
        private int reg, generation, lineGeneration;
    }
}
