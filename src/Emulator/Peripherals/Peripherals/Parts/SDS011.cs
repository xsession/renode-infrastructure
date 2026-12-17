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
    /// Nova Fitness SDS011 laser PM2.5/PM10 sensor, a UART device (9600 8N1). Attach it to an MCU UART by passing
    /// it as <c>uart</c>, or to a <see cref="PinUART"/> (SoftwareSerial pins) with AttachDevice.
    /// Data report (SDS011 specification V1.3): AA C0 PM2.5_L PM2.5_H PM10_L PM10_H ID1 ID2 CS AB, values in
    /// 0.1 ug/m3, CS = low byte of the sum of bytes 2..7; once a second in active reporting mode (the default).
    /// Commands (Laser Dust Sensor Control Protocol V1.3, as the Nova Fitness library and sds011 drivers build them):
    /// AA B4 SUB d3..d14 ID1 ID2 CS AB, CS = low byte of the sum of bytes 2..16, ID FF FF = every sensor. Answers
    /// AA C5 SUB d3 d4 d5 ID1 ID2 CS AB with d3 = 0 for a query, 1 for a set: SUB 02 reporting mode (d4 0 active,
    /// 1 query), 04 query data (answered with a C0 report), 05 set device ID (new ID in command bytes 13..14),
    /// 06 sleep/work (d4 0 sleep, 1 work), 07 firmware version (d3..d5 year, month, day), 08 working period
    /// (d4 0 continuous, 1..30 minutes: work 30 s, report, sleep the rest of the period).
    /// Not in the documents at hand, chosen here: asleep, the sensor answers only the sleep/work command (fan and
    /// laser off); a command reaching it with a bad checksum or another device ID is ignored; answers leave
    /// <see cref="ResponseLatency"/> s after the command. GPIO outputs <see cref="Pm25Pwm"/> and <see cref="Pm10Pwm"/>
    /// are the PWM outputs of the specification (pins 2 and 4; 1004 ms cycle, 2 ms high at the start, 2 ms low at the
    /// end, range 0-999 ug/m3); the specification gives no formula, so the high time is taken as 2 ms + 1000 ms x
    /// value / 999.
    /// </summary>
    public class SDS011 : IUART
    {
        public SDS011(IMachine machine, IUART uart = null, int deviceId = 0xA160)
        {
            this.machine = machine;
            this.uart = uart;
            defaultId = deviceId;
            Pm25Pwm = new GPIO();
            Pm10Pwm = new GPIO();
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

        public GPIO Pm25Pwm { get; }
        public GPIO Pm10Pwm { get; }

        /// <summary>PM2.5 and PM10 (ug/m3, 0.1 resolution).</summary>
        public double Pm25 { get; set; } = 12.3;
        public double Pm10 { get; set; } = 25.6;

        public int DeviceId { get; set; }
        public int FirmwareYear { get; set; } = 15;
        public int FirmwareMonth { get; set; } = 7;
        public int FirmwareDay { get; set; } = 10;
        public double ResponseLatency { get; set; } = 0.02;

        public bool QueryMode { get; private set; }
        public bool Sleeping { get; private set; }
        public int WorkingPeriod { get; private set; }
        public int Reports { get; private set; }
        public int Commands { get; private set; }
        public string State => Sleeping ? "sleeping" : QueryMode ? "query" : "active";

        public void Reset()
        {
            rx.Clear();
            DeviceId = defaultId;
            QueryMode = false;
            Sleeping = false;
            WorkingPeriod = 0;
            Reports = 0;
            Commands = 0;
            Restart();
            StartPwm();
        }

        public void WriteChar(byte value)
        {
            if(rx.Count == 0 && value != 0xAA)
            {
                return;
            }
            rx.Add(value);
            if(rx.Count < 19)
            {
                return;
            }
            var f = rx.ToArray();
            var sum = 0;
            for(var i = 2; i <= 16; i++)
            {
                sum += f[i];
            }
            if(f[1] != 0xB4 || f[18] != 0xAB || (byte)sum != f[17])
            {
                // out of step or damaged: drop one byte and look for the next AA
                rx.RemoveAt(0);
                var next = rx.IndexOf(0xAA);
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
            var id = (f[15] << 8) | f[16];
            if(id != 0xFFFF && id != DeviceId)
            {
                return;
            }
            Command(f);
        }

        private void Command(byte[] f)
        {
            Commands++;
            var sub = f[2];
            var set = f[3] == 1;
            if(Sleeping && sub != 0x06)
            {
                return;
            }
            switch(sub)
            {
            case 0x02:
                if(set)
                {
                    QueryMode = f[4] == 1;
                    Restart();
                }
                Answer(0xC5, 0x02, (byte)(set ? 1 : 0), (byte)(QueryMode ? 1 : 0), 0);
                break;
            case 0x04:
                Later(SendReport);
                break;
            case 0x05:
                DeviceId = (f[13] << 8) | f[14];
                Answer(0xC5, 0x05, 0, 0, 0);
                break;
            case 0x06:
                if(set)
                {
                    Sleeping = f[4] == 0;
                    Restart();
                }
                Answer(0xC5, 0x06, (byte)(set ? 1 : 0), (byte)(Sleeping ? 0 : 1), 0);
                break;
            case 0x07:
                Answer(0xC5, 0x07, (byte)FirmwareYear, (byte)FirmwareMonth, (byte)FirmwareDay);
                break;
            case 0x08:
                if(set && f[4] <= 30)
                {
                    WorkingPeriod = f[4];
                    Restart();
                }
                Answer(0xC5, 0x08, (byte)(set ? 1 : 0), (byte)WorkingPeriod, 0);
                break;
            default:
                this.Log(LogLevel.Warning, "SDS011: unknown command {0:X2}", sub);
                break;
            }
        }

        private void Answer(byte cmd, byte d2, byte d3, byte d4, byte d5)
        {
            var id = DeviceId;
            Later(() => SendFrame(cmd, d2, d3, d4, d5, (byte)(id >> 8), (byte)id));
        }

        private void Later(Action a)
        {
            var g = generation;
            PartTime.After(machine, ResponseLatency, () =>
            {
                if(g == generation)
                {
                    a();
                }
            });
        }

        // (re)starts the active reporting in the current state: every second, or once per working period
        private void Restart()
        {
            var g = ++generation;
            if(Sleeping || QueryMode)
            {
                return;
            }
            if(WorkingPeriod == 0)
            {
                Action tick = null;
                tick = () =>
                {
                    if(g == generation)
                    {
                        SendReport();
                        PartTime.After(machine, 1.0, tick);
                    }
                };
                PartTime.After(machine, 1.0, tick);
                return;
            }
            Action cycle = null;
            cycle = () =>
            {
                if(g == generation)
                {
                    SendReport();
                    PartTime.After(machine, WorkingPeriod * 60.0, cycle);
                }
            };
            PartTime.After(machine, 30.0, cycle);
        }

        private void SendReport()
        {
            var p25 = Raw(Pm25);
            var p10 = Raw(Pm10);
            Reports++;
            SendFrame(0xC0, (byte)p25, (byte)(p25 >> 8), (byte)p10, (byte)(p10 >> 8), (byte)(DeviceId >> 8), (byte)DeviceId);
        }

        private static int Raw(double v)
        {
            return Math.Max(0, Math.Min(9999, (int)Math.Round(v * 10)));
        }

        private void SendFrame(byte cmd, byte b2, byte b3, byte b4, byte b5, byte b6, byte b7)
        {
            var f = new byte[] { 0xAA, cmd, b2, b3, b4, b5, b6, b7, 0, 0xAB };
            f[8] = (byte)(b2 + b3 + b4 + b5 + b6 + b7);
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

        // PWM outputs: 1004 ms cycle, high 2 ms + 1000 ms x value / 999 (low while asleep)
        private void StartPwm()
        {
            var g = ++pwmGeneration;
            Action cycle = null;
            cycle = () =>
            {
                if(g != pwmGeneration)
                {
                    return;
                }
                if(!Sleeping)
                {
                    Pulse(Pm25Pwm, Pm25, g);
                    Pulse(Pm10Pwm, Pm10, g);
                }
                PartTime.After(machine, 1.004, cycle);
            };
            cycle();
        }

        private void Pulse(GPIO pin, double value, int g)
        {
            pin.Set(true);
            PartTime.After(machine, 0.002 + Math.Max(0, Math.Min(999, value)) / 999.0, () =>
            {
                if(g == pwmGeneration)
                {
                    pin.Set(false);
                }
            });
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly int defaultId;
        private readonly List<byte> rx = new List<byte>();
        private int generation, pwmGeneration;
    }
}
