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
    /// Hi-Link HLK-LD2410 / LD2410B / LD2410C 24 GHz human presence radar, a UART device (256000 8N1 by default) with
    /// the OUT pin (<see cref="Out"/>: high while someone is present). Attach it by passing an MCU UART as <c>uart</c>.
    /// Report frames (LD2410B protocol V1.04 2.3): F4 F3 F2 F1, 2-byte little-endian length, data type (02 basic,
    /// 01 engineering), AA, target state (0 none, 1 moving, 2 stationary, 3 both), moving distance (cm, 2 bytes),
    /// moving energy, stationary distance (cm), stationary energy, detection distance (cm); engineering mode adds the
    /// maximum moving and static gate numbers N (8), the moving energy of gates 0..N, the static energy of gates 0..N
    /// and the "retain data", here (ESPHome's ld2410 offsets 37/38) the light value and the OUT pin state; then 55 00
    /// and F8 F7 F6 F5. Commands (2.2) FD FC FB FA, length, command word, value, 04 03 02 01; the ACK has the command
    /// word | 0x0100 and a status word (0 success, 1 failure). Only enable- and end-configuration (FF, FE) are accepted
    /// outside configuration mode (FE is answered there too: MyLD2410's begin() fails without that ACK, so the real
    /// module must give it). FF (ACK: protocol 0x0001, buffer 0x0040), FE, 60 maximum moving / static gate (2..8) and
    /// no-one duration, 61 read parameters, 62/63 engineering mode on/off, 64 gate sensitivities (gate FFFF: all),
    /// A0 firmware (type 0, V1.02.22062416 as in the manual's example), A1 baud index (1..8 = 9600 .. 460800, used
    /// after a restart), A2 factory reset (used after a restart), A3 restart, A4 Bluetooth, A5 MAC, and from the
    /// LD2410C protocol AA/AB distance resolution (0 = 0.75 m, 1 = 0.2 m a gate; used after a restart).
    /// AD/AE light control (function, threshold, OUT level) follow ESPHome's ld2410 component.
    /// The scene is <see cref="MovingDistance"/>/<see cref="MovingEnergy"/> and <see cref="StationaryDistance"/>/
    /// <see cref="StationaryEnergy"/> (energy 0 = no such target). A target counts when its gate (distance / gate
    /// size) is within the configured maximum gate and its energy is above that gate's sensitivity (manual 1.2.2);
    /// after the last target leaves, the module keeps reporting it for the no-one duration.
    /// Not in the manuals, so chosen here: a report every <see cref="ReportInterval"/> s (0.1), no reports in
    /// configuration mode, the detection distance is the nearer target's distance, engineering gate energies are the
    /// target energies at their gates and 0 elsewhere, gate 0/1 static sensitivities 25 (the manual's read-back
    /// example; its defaults table says they cannot be set), the ACK comes 2 ms after the command, a restart takes
    /// <see cref="StartupTime"/> s, unknown commands are answered with status 1, MAC 8F 27 2E B8 0F 65 (the manual's
    /// example). With light control on, OUT goes high only when presence and the light condition hold.
    /// </summary>
    public class LD2410 : IUART
    {
        public LD2410(IMachine machine, IUART uart = null)
        {
            this.machine = machine;
            this.uart = uart;
            Out = new GPIO();
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            FactoryDefaults();
            ApplyPending();
            Reset();
        }

        public GPIO Out { get; }

        /// <summary>The line rate. Setting it stands for a module whose baud rate was changed before (command A1,
        /// kept in its flash): one of 9600, 19200, 38400, 57600, 115200, 230400, 256000, 460800.</summary>
        public uint BaudRate
        {
            get => Bauds[baudIndex];
            set
            {
                var index = Array.LastIndexOf(Bauds, value);
                if(index < 1)
                {
                    throw new RecoverableException($"LD2410: {value} is not one of the module's baud rates");
                }
                baudIndex = pendingBaudIndex = index;
            }
        }
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        // the scene
        public int MovingDistance { get; set; } = 150;
        public int MovingEnergy { get; set; }
        public int StationaryDistance { get; set; } = 150;
        public int StationaryEnergy { get; set; }
        /// <summary>Light sensor value (LD2410B/C), 0..255.</summary>
        public int Light { get; set; } = 100;

        public double ReportInterval { get; set; } = 0.1;
        public double StartupTime { get; set; } = 0.5;
        public double AckLatency { get; set; } = 0.002;

        // the state
        public int TargetState { get; private set; }
        public bool Present => TargetState != 0;
        public bool ConfigMode { get; private set; }
        public bool EngineeringMode { get; private set; }
        public int MaxMovingGate { get; private set; }
        public int MaxStationaryGate { get; private set; }
        public int NoOneDuration { get; private set; }
        public int Frames { get; private set; }
        public int Commands { get; private set; }
        public bool Bluetooth { get; private set; }
        public int LightFunction { get; private set; }
        public int LightThreshold { get; private set; }
        public int OutLevel { get; private set; }
        /// <summary>Gate size in centimetres (75 or 20).</summary>
        public int GateSize => resolution == 1 ? 20 : 75;

        public int MovingSensitivity(int gate) => motion[Math.Max(0, Math.Min(8, gate))];
        public int StationarySensitivity(int gate) => rest[Math.Max(0, Math.Min(8, gate))];

        public void Reset()
        {
            rx.Clear();
            ConfigMode = false;
            EngineeringMode = false;
            Frames = 0;
            Commands = 0;
            TargetState = 0;
            heldState = 0;
            holdUntil = -1;
            Out.Unset();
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
            if(length < 2 || length > 64)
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
                this.Log(LogLevel.Warning, "LD2410: command frame without its end");
                return;
            }
            var data = new byte[length];
            Array.Copy(f, 6, data, 0, length);
            Command(data);
        }

        private void Command(byte[] d)
        {
            var word = d[0] | (d[1] << 8);
            int U16(int i) => i + 1 < d.Length ? d[i] | (d[i + 1] << 8) : 0;
            int U32(int i) => i + 3 < d.Length ? d[i] | (d[i + 1] << 8) | (d[i + 2] << 16) | (d[i + 3] << 24) : 0;
            if(!ConfigMode && word != 0x00FF && word != 0x00FE)
            {
                return;     // "invalid" outside configuration mode: no ACK
            }
            Commands++;
            switch(word)
            {
            case 0x00FF:
                ConfigMode = true;
                Ack(word, 0, 0x01, 0x00, 0x40, 0x00);
                break;
            case 0x00FE:
                ConfigMode = false;
                Ack(word, 0);
                break;
            case 0x0060:
            {
                var ok = true;
                int mv = MaxMovingGate, st = MaxStationaryGate, idle = NoOneDuration;
                for(var i = 2; i + 5 < d.Length; i += 6)
                {
                    var p = U16(i);
                    var v = U32(i + 2);
                    if(p == 0) { mv = v; }
                    else if(p == 1) { st = v; }
                    else if(p == 2) { idle = v; }
                    else { ok = false; }
                }
                if(mv < 2 || mv > 8 || st < 2 || st > 8 || idle < 0 || idle > 65535)
                {
                    ok = false;
                }
                if(ok)
                {
                    MaxMovingGate = mv;
                    MaxStationaryGate = st;
                    NoOneDuration = idle;
                }
                Ack(word, ok ? 0 : 1);
                break;
            }
            case 0x0061:
            {
                var r = new List<byte> { 0xAA, 8, (byte)MaxMovingGate, (byte)MaxStationaryGate };
                for(var g = 0; g <= 8; g++)
                {
                    r.Add((byte)motion[g]);
                }
                for(var g = 0; g <= 8; g++)
                {
                    r.Add((byte)rest[g]);
                }
                r.Add((byte)NoOneDuration);
                r.Add((byte)(NoOneDuration >> 8));
                Ack(word, 0, r.ToArray());
                break;
            }
            case 0x0062:
                EngineeringMode = true;
                Ack(word, 0);
                break;
            case 0x0063:
                EngineeringMode = false;
                Ack(word, 0);
                break;
            case 0x0064:
            {
                int gate = -1, m = -1, s = -1;
                var ok = true;
                for(var i = 2; i + 5 < d.Length; i += 6)
                {
                    var p = U16(i);
                    var v = U32(i + 2);
                    if(p == 0) { gate = v; }
                    else if(p == 1) { m = v; }
                    else if(p == 2) { s = v; }
                    else { ok = false; }
                }
                if(m < 0 || m > 100 || s < 0 || s > 100 || !(gate == 0xFFFF || (gate >= 0 && gate <= 8)))
                {
                    ok = false;
                }
                if(ok)
                {
                    for(var g = 0; g <= 8; g++)
                    {
                        if(gate == 0xFFFF || gate == g)
                        {
                            motion[g] = m;
                            rest[g] = s;
                        }
                    }
                }
                Ack(word, ok ? 0 : 1);
                break;
            }
            case 0x00A0:
                // firmware type 0000, major 0x0102, minor 0x22062416: V1.02.22062416
                Ack(word, 0, 0x00, 0x00, 0x02, 0x01, 0x16, 0x24, 0x06, 0x22);
                break;
            case 0x00A1:
            {
                var index = U16(2);
                var ok = index >= 1 && index <= 8;
                if(ok)
                {
                    pendingBaudIndex = index;
                }
                Ack(word, ok ? 0 : 1);
                break;
            }
            case 0x00A2:
                FactoryDefaults();
                Ack(word, 0);
                break;
            case 0x00A3:
                Ack(word, 0);
                PartTime.After(machine, AckLatency + 0.001, () =>
                {
                    ApplyPending();
                    Reset();
                });
                break;
            case 0x00A4:
                Bluetooth = U16(2) != 0;
                Ack(word, 0);
                break;
            case 0x00A5:
                Ack(word, 0, 0x8F, 0x27, 0x2E, 0xB8, 0x0F, 0x65);
                break;
            case 0x00AA:
            {
                var index = U16(2);
                var ok = index == 0 || index == 1;
                if(ok)
                {
                    pendingResolution = index;
                }
                Ack(word, ok ? 0 : 1);
                break;
            }
            case 0x00AB:
                // the configured value, even before the restart applies it (aio-ld2410's protocol notes)
                Ack(word, 0, (byte)pendingResolution, 0x00);
                break;
            case 0x00AD:
                if(d.Length >= 5 && d[2] <= 2 && d[4] <= 1)
                {
                    LightFunction = d[2];
                    LightThreshold = d[3];
                    OutLevel = d[4];
                    Ack(word, 0);
                }
                else
                {
                    Ack(word, 1);
                }
                break;
            case 0x00AE:
                Ack(word, 0, (byte)LightFunction, (byte)LightThreshold, (byte)OutLevel, 0x00);
                break;
            default:
                this.Log(LogLevel.Warning, "LD2410: unknown command word {0:X4}", word);
                Ack(word, 1);
                break;
            }
        }

        private void FactoryDefaults()
        {
            // manual table 7
            MaxMovingGate = 8;
            MaxStationaryGate = 8;
            NoOneDuration = 5;
            pendingBaudIndex = 7;
            pendingResolution = 0;
            var m = new[] { 50, 50, 40, 30, 20, 15, 15, 15, 15 };
            var s = new[] { 25, 25, 40, 40, 30, 30, 20, 20, 20 };
            Array.Copy(m, motion, 9);
            Array.Copy(s, rest, 9);
            Bluetooth = true;
            LightFunction = 0;
            LightThreshold = 0x80;
            OutLevel = 0;
        }

        private void ApplyPending()
        {
            baudIndex = pendingBaudIndex;
            resolution = pendingResolution;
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
                    Measure();
                    if(!ConfigMode)
                    {
                        SendReport();
                    }
                    PartTime.After(machine, ReportInterval, tick);
                };
                tick();
            });
        }

        private int Gate(int cm) => Math.Max(0, cm) / GateSize;

        private void Measure()
        {
            var state = 0;
            var mg = Gate(MovingDistance);
            if(MovingEnergy > 0 && mg <= MaxMovingGate && MovingEnergy > motion[Math.Min(8, mg)])
            {
                state |= 1;
            }
            var sg = Gate(StationaryDistance);
            if(StationaryEnergy > 0 && sg <= MaxStationaryGate && StationaryEnergy > rest[Math.Min(8, sg)])
            {
                state |= 2;
            }
            var now = PartTime.Now(machine);
            if(state != 0)
            {
                heldState = state;
                heldMoving = (MovingDistance, Math.Min(100, MovingEnergy));
                heldStationary = (StationaryDistance, Math.Min(100, StationaryEnergy));
                holdUntil = now + NoOneDuration;
                TargetState = state;
            }
            else if(heldState != 0 && now < holdUntil)
            {
                TargetState = heldState;
            }
            else
            {
                heldState = 0;
                TargetState = 0;
            }
            var light = LightFunction == 0 || (LightFunction == 1 && Light < LightThreshold) || (LightFunction == 2 && Light > LightThreshold);
            Out.Set(TargetState != 0 && light);
        }

        private void SendReport()
        {
            int md = 0, me = 0, sd = 0, se = 0;
            if((TargetState & 1) != 0)
            {
                (md, me) = heldMoving;
            }
            if((TargetState & 2) != 0)
            {
                (sd, se) = heldStationary;
            }
            var detection = (TargetState & 3) == 3 ? Math.Min(md, sd) : (TargetState & 1) != 0 ? md : sd;
            var body = new List<byte>
            {
                (byte)(EngineeringMode ? 0x01 : 0x02), 0xAA, (byte)TargetState,
                (byte)md, (byte)(md >> 8), (byte)me,
                (byte)sd, (byte)(sd >> 8), (byte)se,
                (byte)detection, (byte)(detection >> 8)
            };
            if(EngineeringMode)
            {
                body.Add(8);
                body.Add(8);
                for(var g = 0; g <= 8; g++)
                {
                    body.Add((byte)(MovingEnergy > 0 && Math.Min(8, Gate(MovingDistance)) == g ? Math.Min(100, MovingEnergy) : 0));
                }
                for(var g = 0; g <= 8; g++)
                {
                    body.Add((byte)(StationaryEnergy > 0 && Math.Min(8, Gate(StationaryDistance)) == g ? Math.Min(100, StationaryEnergy) : 0));
                }
                body.Add((byte)Math.Max(0, Math.Min(255, Light)));
                body.Add((byte)(Out.IsSet ? 1 : 0));
            }
            body.Add(0x55);
            body.Add(0x00);
            Frames++;
            Send(Frame(ReportHeader, body, ReportEnd), 0);
        }

        private void Ack(int word, int status, params byte[] values)
        {
            var body = new List<byte> { (byte)word, (byte)((word >> 8) | 0x01), (byte)status, 0x00 };
            body.AddRange(values);
            Send(Frame(Header, body, CommandEnd), AckLatency);
        }

        private static byte[] Frame(byte[] head, List<byte> body, byte[] end)
        {
            var f = new List<byte>(head);
            f.Add((byte)body.Count);
            f.Add((byte)(body.Count >> 8));
            f.AddRange(body);
            f.AddRange(end);
            return f.ToArray();
        }

        private void Send(byte[] bytes, double delay)
        {
            Action go = () =>
            {
                // a receiver at another baud rate sees garbage: nothing is delivered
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

        private static readonly uint[] Bauds = { 256000, 9600, 19200, 38400, 57600, 115200, 230400, 256000, 460800 };
        private static readonly byte[] Header = { 0xFD, 0xFC, 0xFB, 0xFA };
        private static readonly byte[] CommandEnd = { 0x04, 0x03, 0x02, 0x01 };
        private static readonly byte[] ReportHeader = { 0xF4, 0xF3, 0xF2, 0xF1 };
        private static readonly byte[] ReportEnd = { 0xF8, 0xF7, 0xF6, 0xF5 };

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> rx = new List<byte>();
        private readonly int[] motion = new int[9];
        private readonly int[] rest = new int[9];
        private int baudIndex, pendingBaudIndex, resolution, pendingResolution;
        private int heldState;
        private (int, int) heldMoving, heldStationary;
        private double holdUntil;
        private bool running;
        private int generation;
    }
}
