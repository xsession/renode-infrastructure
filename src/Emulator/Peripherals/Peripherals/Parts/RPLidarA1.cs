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
    /// Slamtec RPLIDAR A1 (A1M8) 360-degree laser scanner, UART 115200 8N1, request/response protocol. A request is A5, a
    /// command byte (bit 7 set: size, payload and an XOR checksum follow). Answers begin with the response descriptor
    /// A5 5A, a 32-bit little-endian word (size in bits 0..29, send mode in bits 30..31: 1 = a stream of answers), type.
    /// <list type="bullet">
    /// <item>0x25 STOP, 0x40 RESET: no answer (scanning stops).</item>
    /// <item>0x20 SCAN, 0x21 FORCE_SCAN: A5 5A 05 00 00 40 81, then 5-byte nodes at <see cref="SampleRate"/>: quality
    /// (bits 2..7) | !S (bit 1) | S (bit 0, set for the first node of a new revolution), angle_q6 (deg x 64) shifted left
    /// once with check bit 1 (16 bits), distance_q2 (mm x 4, 16 bits, 0 = no return).</item>
    /// <item>0x50 GET_INFO: type 0x04, 20 bytes - model, firmware minor, major, hardware, 16-byte serial number.</item>
    /// <item>0x52 GET_HEALTH: type 0x06, 3 bytes - status (0 good), error code (16 bits).</item>
    /// <item>0x59 GET_SAMPLERATE: type 0x15, the standard and express sample times in us (16 bits each).</item>
    /// </list>
    /// GPIO input 0 = MOTOCTL when <c>motorControl</c> is set (scan nodes only while it is high; otherwise the motor
    /// always runs).
    /// Sources: robopeak/rplidar_arduino (RPLidar.h/.cpp, rplidar_cmd.h, rplidar_protocol.h: 115200, sync bytes A5 /
    /// A5 5A, payload flag 0x80 and XOR checksum, command and answer type codes, descriptor bit fields, node layout and
    /// scaling, the info and health structs), Slamtec rplidar_sdk sl_lidar_cmd.h (GET_SAMPLERATE 0x59, type 0x15, its
    /// two fields), Waveshare's RPLIDAR A1 page (115200, 5.5 Hz typical scan rate, 8000 Hz sample rate), Slamtec's A1M8
    /// data sheet (older units sample 2000 times a second, 8000 needs firmware 1.24).
    /// Not in the sources, so chosen here: the standard scan at 2000 samples/s (express 8000 is not modelled: command 0x82
    /// gets no answer), 5.5 Hz rotation, quality 47, the info values (model 0x18, firmware 1.29, hardware 7, serial
    /// 0..15), the descriptor after 1 ms, a RESET restarting after 2 ms, a new SCAN while scanning restarting the scan.
    /// </summary>
    public class RPLidarA1 : IUART, IGPIOReceiver
    {
        public RPLidarA1(IMachine machine, IUART uart = null, bool motorControl = false)
        {
            this.machine = machine;
            this.uart = uart;
            this.motorControl = motorControl;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Reset();
        }

        public uint BaudRate => 115200;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        public double RotationHz { get; set; } = 5.5;
        public double SampleRate { get; set; } = 2000;
        public int Quality { get; set; } = 47;
        /// <summary>Distance in every direction outside the sectors, mm (0 = no return).</summary>
        public double Distance { get; set; } = 1500;
        public bool Motor => !motorControl || motorPin;
        public bool Scanning { get; private set; }
        public int Nodes { get; private set; }
        public int Revolutions { get; private set; }
        public int HealthStatus { get; set; }
        public int HealthError { get; set; }

        public void SetSector(double from, double to, double mm)
        {
            sectors.Add((from, to, mm));
        }

        public void ClearSectors()
        {
            sectors.Clear();
        }

        public double DistanceAt(double degrees)
        {
            var a = ((degrees % 360) + 360) % 360;
            var d = Distance;
            foreach(var (from, to, mm) in sectors)
            {
                var span = ((to - from) % 360 + 360) % 360;
                if(((a - from) % 360 + 360) % 360 <= span)
                {
                    d = mm;
                }
            }
            return d;
        }

        public void Reset()
        {
            generation++;
            rx.Clear();
            Scanning = false;
            Nodes = 0;
            Revolutions = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                motorPin = value;
            }
        }

        public void WriteChar(byte value)
        {
            rx.Add(value);
            if(rx[0] != 0xA5)
            {
                rx.Clear();
                return;
            }
            if(rx.Count < 2)
            {
                return;
            }
            var cmd = rx[1];
            if((cmd & 0x80) != 0)
            {
                if(rx.Count < 3 || rx.Count < 4 + rx[2])
                {
                    return;
                }
                byte x = 0;
                for(var i = 0; i < rx.Count - 1; i++)
                {
                    x ^= rx[i];
                }
                var good = x == rx[rx.Count - 1];
                rx.Clear();
                this.Log(LogLevel.Warning, "RPLIDAR: command {0:X2} with payload ({1}) not modelled", cmd, good ? "checksum ok" : "bad checksum");
                return;
            }
            rx.Clear();
            Command(cmd);
        }

        private void Command(byte cmd)
        {
            switch(cmd)
            {
            case 0x25:
                generation++;
                Scanning = false;
                break;
            case 0x40:
                generation++;
                Scanning = false;
                PartTime.After(machine, 0.002, Reset);
                break;
            case 0x20:
            case 0x21:
                StartScan();
                break;
            case 0x50:
            {
                var d = new List<byte> { 0x18, 29, 1, 7 };
                for(var i = 0; i < 16; i++)
                {
                    d.Add((byte)i);
                }
                Answer(0x04, d.ToArray());
                break;
            }
            case 0x52:
                Answer(0x06, (byte)HealthStatus, (byte)HealthError, (byte)(HealthError >> 8));
                break;
            case 0x59:
            {
                var std = (int)Math.Round(1e6 / SampleRate);
                Answer(0x15, (byte)std, (byte)(std >> 8), 125, 0);
                break;
            }
            default:
                this.Log(LogLevel.Warning, "RPLIDAR: unknown command {0:X2}", cmd);
                break;
            }
        }

        private void Answer(byte type, params byte[] data)
        {
            var f = new List<byte>(Descriptor(data.Length, 0, type));
            f.AddRange(data);
            PartTime.After(machine, 0.001, () => Send(f.ToArray()));
        }

        private static byte[] Descriptor(int size, int mode, byte type)
        {
            var w = (uint)size | ((uint)mode << 30);
            return new byte[] { 0xA5, 0x5A, (byte)w, (byte)(w >> 8), (byte)(w >> 16), (byte)(w >> 24), type };
        }

        private void StartScan()
        {
            var g = ++generation;
            Scanning = true;
            var angle = 0.0;
            var first = true;
            PartTime.After(machine, 0.001, () =>
            {
                if(g != generation)
                {
                    return;
                }
                Send(Descriptor(5, 1, 0x81));
                Action tick = null;
                tick = () =>
                {
                    if(g != generation)
                    {
                        return;
                    }
                    if(Motor)
                    {
                        var start = first;
                        first = false;
                        var q6 = (int)Math.Round(angle * 64) & 0x7FFF;
                        var d = DistanceAt(angle);
                        var q2 = d > 0 ? (int)Math.Min(0xFFFF, Math.Round(d * 4)) : 0;
                        var quality = d > 0 ? Quality : 0;
                        var angleField = (q6 << 1) | 1;
                        Send(new byte[] { (byte)((quality << 2) | (start ? 1 : 2)), (byte)angleField, (byte)(angleField >> 8), (byte)q2, (byte)(q2 >> 8) });
                        Nodes++;
                        angle += 360 * RotationHz / SampleRate;
                        if(angle >= 360)
                        {
                            angle -= 360;
                            first = true;
                            Revolutions++;
                        }
                    }
                    PartTime.After(machine, 1 / SampleRate, tick);
                };
                PartTime.After(machine, 1 / SampleRate, tick);
            });
        }

        private void Send(byte[] bytes)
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
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly bool motorControl;
        private readonly List<byte> rx = new List<byte>();
        private readonly List<(double, double, double)> sectors = new List<(double, double, double)>();
        private bool motorPin;
        private int generation;
    }
}
