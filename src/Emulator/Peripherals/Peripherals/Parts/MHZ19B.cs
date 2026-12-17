//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Text;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Winsen MH-Z19B NDIR CO2 sensor, a UART device (9600 8N1). Attach it to an MCU UART by passing it as
    /// <c>uart</c>, or to a <see cref="PinUART"/> (SoftwareSerial pins) with AttachDevice.
    /// Commands are 9 bytes FF 01 CMD b3..b7 CS, answers FF CMD r2..r7 CS; CS = 0x100 - (sum of bytes 1..7)
    /// (data sheet V1.3). Data sheet commands: 86 read CO2 (r2..r3 ppm, clamped to the detection range),
    /// 87 zero calibration (the reading becomes 400 ppm), 88 span calibration (b3..b4 ppm: the reading becomes that
    /// value, about the 400 ppm zero point), 79 ABC on (b3 = A0) / off (00), 99 detection range (b4..b7, 2000, 5000
    /// or 10000). The data sheet says 79/87/88/99 return nothing; they are answered as revspace.nl/MH-Z19B observed
    /// (79/99: FF CMD 01 ..., 88: r2..r3 = b3..b4, 87: FF 87 00 ...) because the MH-Z19 library waits for an answer.
    /// From revspace.nl and the WifWaf MH-Z19 library (not in the data sheet): 86 r4 = temperature + 40 C,
    /// r6/r7 ABC counters; 85 r2..r3 = temperature x 100 (as the library reads it), r4..r5 = CO2 before clamping,
    /// r6..r7 = minimum light ADC; 84 r2..r3 = raw light / 2, r4..r5 = 32000; 7D r7 = ABC on; 9B r2..r5 = range;
    /// 9C r4..r5 = background CO2 (400); A0 r2..r5 = firmware version (ASCII, <see cref="Firmware"/>);
    /// A2 = the previous answer's r2..r7; A3 r3 = temperature adjustment (40); 78 = reset (no answer); 8D = MCU reset.
    /// Unknown commands are not answered. HD (GPIO input 0) held low for 7 s or more does a zero calibration.
    /// <see cref="Pwm"/> is the PWM output (data sheet): 1004 ms cycle, high 2 ms + 1000 ms x C/range, low the rest.
    /// The detection range after power up is the <c>range</c> parameter (5000 ppm; the data sheet does not give the default).
    /// <see cref="Co2"/> is the true concentration; the reading is 400 + (Co2 + zero offset - 400) x span gain.
    /// </summary>
    public class MHZ19B : IUART, IGPIOReceiver
    {
        public MHZ19B(IMachine machine, IUART uart = null, bool pwm = true, int range = 5000)
        {
            this.machine = machine;
            defaultRange = range;
            this.uart = uart;
            Pwm = new GPIO();
            pwmEnabled = pwm;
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

        public GPIO Pwm { get; }

        /// <summary>True CO2 concentration around the sensor (ppm).</summary>
        public int Co2 { get; set; } = 600;
        public double Temperature { get; set; } = 23.5;
        public int RawLight { get; set; } = 35000;
        public string Firmware { get; set; } = "0443";

        public int Range { get; private set; }
        public bool Abc { get; private set; }
        public int Commands { get; private set; }
        public int Calibrations { get; private set; }
        public int ZeroOffset { get; private set; }
        public double SpanGain { get; private set; }

        /// <summary>The CO2 the sensor reports before clamping (ppm).</summary>
        public int Reading => (int)Math.Round(400 + (Co2 + ZeroOffset - 400) * SpanGain);
        /// <summary>The CO2 the sensor reports with command 86 (clamped to the range).</summary>
        public int Limited => Math.Max(0, Math.Min(Range, Reading));

        public void Reset()
        {
            rx.Clear();
            Range = defaultRange;
            Abc = true;
            Commands = 0;
            Calibrations = 0;
            ZeroOffset = 0;
            SpanGain = 1.0;
            last = new byte[6];
            hdLow = false;
            generation++;
            StartPwm();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == !hdLow)
            {
                return;
            }
            hdLow = !value;
            if(hdLow)
            {
                var g = ++hdGeneration;
                PartTime.After(machine, 7.0, () =>
                {
                    if(g == hdGeneration && hdLow)
                    {
                        this.Log(LogLevel.Info, "MH-Z19B: HD low 7 s, zero calibration");
                        ZeroCalibrate();
                    }
                });
            }
            else
            {
                hdGeneration++;
            }
        }

        public void WriteChar(byte value)
        {
            if(rx.Count == 0 && value != 0xFF)
            {
                return;
            }
            rx.Add(value);
            if(rx.Count < 9)
            {
                return;
            }
            var f = rx.ToArray();
            if(f[8] != Checksum(f))
            {
                // out of step (a glitch byte before the command): drop one byte and look for the next FF
                this.Log(LogLevel.Debug, "MH-Z19B: bad checksum, resynchronising");
                rx.RemoveAt(0);
                var next = rx.IndexOf(0xFF);
                if(next < 0)
                {
                    rx.Clear();
                }
                else
                {
                    rx.RemoveRange(0, next);
                }
                return;
            }
            rx.Clear();
            Command(f);
        }

        private void Command(byte[] f)
        {
            Commands++;
            var cmd = f[2];
            var r = new byte[6];
            switch(cmd)
            {
            case 0x86:
            {
                var c = Limited;
                r[0] = (byte)(c >> 8);
                r[1] = (byte)c;
                r[2] = (byte)Math.Max(0, Math.Min(255, (int)Math.Round(Temperature) + 40));
                break;
            }
            case 0x85:
            {
                var t = (int)Math.Round(Temperature * 100);
                var c = Math.Max(0, Math.Min(0xFFFF, Reading));
                r[0] = (byte)(t >> 8);
                r[1] = (byte)t;
                r[2] = (byte)(c >> 8);
                r[3] = (byte)c;
                r[4] = (byte)(RawLight >> 9);
                r[5] = (byte)(RawLight >> 1);
                break;
            }
            case 0x84:
                r[0] = (byte)(RawLight >> 9);
                r[1] = (byte)(RawLight >> 1);
                r[2] = 32000 >> 8;
                r[3] = 32000 & 0xFF;
                break;
            case 0x79:
                Abc = f[3] == 0xA0;
                r[0] = 1;
                break;
            case 0x7D:
                r[5] = (byte)(Abc ? 1 : 0);
                break;
            case 0x87:
                ZeroCalibrate();
                break;
            case 0x88:
            {
                var span = (f[3] << 8) | f[4];
                var now = Co2 + ZeroOffset - 400;
                if(span > 400 && now > 0)
                {
                    SpanGain = (span - 400) / (double)now;
                    Calibrations++;
                }
                r[0] = f[3];
                r[1] = f[4];
                break;
            }
            case 0x99:
            {
                var range = (f[4] << 24) | (f[5] << 16) | (f[6] << 8) | f[7];
                if(range > 0)
                {
                    Range = range;
                }
                r[0] = 1;
                StartPwm();
                break;
            }
            case 0x9B:
                r[0] = (byte)(Range >> 24);
                r[1] = (byte)(Range >> 16);
                r[2] = (byte)(Range >> 8);
                r[3] = (byte)Range;
                break;
            case 0x9C:
                r[2] = 400 >> 8;
                r[3] = 400 & 0xFF;
                r[4] = 1;
                break;
            case 0xA0:
            {
                var v = Encoding.ASCII.GetBytes((Firmware ?? "") + "    ");
                Array.Copy(v, r, 4);
                break;
            }
            case 0xA2:
                Array.Copy(last, r, 6);
                break;
            case 0xA3:
                r[1] = 40;
                break;
            case 0x78:
            case 0x8D:
                rx.Clear();
                return;
            default:
                this.Log(LogLevel.Warning, "MH-Z19B: unknown command {0:X2}", cmd);
                return;
            }
            Answer(cmd, r);
        }

        private void ZeroCalibrate()
        {
            ZeroOffset = 400 - Co2;
            SpanGain = 1.0;
            Calibrations++;
        }

        private void Answer(byte cmd, byte[] r)
        {
            if(cmd != 0xA2)
            {
                Array.Copy(r, last, 6);
            }
            var f = new byte[9];
            f[0] = 0xFF;
            f[1] = cmd;
            Array.Copy(r, 0, f, 2, 6);
            f[8] = Checksum(f);
            // a receiver at another baud rate sees garbage: nothing is delivered
            if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
            {
                return;
            }
            foreach(var b in f)
            {
                CharReceived?.Invoke(b);
                uart?.WriteChar(b);
            }
        }

        private static byte Checksum(byte[] f)
        {
            byte s = 0;
            for(var i = 1; i < 8; i++)
            {
                s += f[i];
            }
            return (byte)(0xFF - s + 1);
        }

        // PWM: a 1004 ms cycle, high 2 ms + 1000 ms x C / range, then low (C = the clamped reading)
        private void StartPwm()
        {
            var g = ++pwmGeneration;
            if(!pwmEnabled)
            {
                return;
            }
            Action cycle = null;
            cycle = () =>
            {
                if(g != pwmGeneration)
                {
                    return;
                }
                var high = 0.002 + 1.0 * Limited / Math.Max(1, Range);
                Pwm.Set(true);
                PartTime.After(machine, high, () =>
                {
                    if(g == pwmGeneration)
                    {
                        Pwm.Set(false);
                    }
                });
                PartTime.After(machine, 1.004, cycle);
            };
            cycle();
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly bool pwmEnabled;
        private readonly int defaultRange;
        private readonly List<byte> rx = new List<byte>();
        private byte[] last = new byte[6];
        private bool hdLow;
        private int generation, hdGeneration, pwmGeneration;
    }
}
