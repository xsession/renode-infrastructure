//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Hi-Link HLK-LD2420 24 GHz human presence radar, a UART device (115200 8N1 on firmware v1.5.3 and later, whose TX is
    /// on OT1) with the OT2 presence output (<see cref="Out"/>, high while someone is present). Attach it by passing an MCU
    /// UART as <c>uart</c>. Command framing as the <see cref="LD2410"/>'s (see <see cref="HiLinkRadar"/>).
    /// <para>Output modes (system parameter 0x0000): 0x64 simple (the default: text lines "ON" or "OFF", and "Range N"
    /// with the distance in cm while someone is present, each ending CR LF) and 0x04 energy (45-byte frames F4 F3 F2 F1, length
    /// 23 00, presence byte, distance in cm (16 bits, low first), the energies of the 16 gates (16 bits each),
    /// F8 F7 F6 F5). Debug mode (0x00, raw Doppler data) is not modelled: the module then sends nothing.</para>
    /// <para>Commands (ESPHome's ld2420 component): FF enable configuration (answer: protocol version 0x0002), FE end,
    /// 0x0000 firmware version (answer: length, then the text "v1.5.5"), 0x0007 write and 0x0008 read the detection
    /// parameters (16-bit address, 32-bit value; 0x0000 minimum gate, 0x0001 maximum gate, 0x0004 hold time in s,
    /// 0x0010+n trigger and 0x0020+n hold thresholds of gate n; factory 1, 12, 120 s and ESPHome's factory thresholds),
    /// 0x0012 write and 0x0013 read system parameters (0x0000 the output mode), 0x0011 serial number, 0x0068 restart (no
    /// answer).</para>
    /// <para>The scene: one target at <see cref="Distance"/> cm with energy <see cref="Energy"/> (0 = nobody). It is
    /// detected when its gate (distance / <see cref="GateSize"/>) lies between the minimum and maximum gate and its energy
    /// exceeds the gate's trigger threshold (0x0010+n); it stays detected while the energy exceeds the hold threshold
    /// (0x0020+n), and for the hold time after that.</para>
    /// Not in the sources read, so chosen here: the gate size (70 cm: 12 factory gates then cover the module's 8 m),
    /// the meaning of the two threshold sets (ESPHome calls them move and still; trigger and hold here), the report rate
    /// (10 Hz), the line order ("ON" then "Range N"; "OFF" alone), that no Range line follows "OFF", the gate energies
    /// (the target's energy at its gate, 0 elsewhere), the energy frame's distance (0 when nobody is there), the firmware
    /// text, the serial number ("LD2420SN0001"), the chip-register commands 0x0001/0x0002 (accepted, reading 0), unknown
    /// commands answered with status 1, no reports in configuration mode, a restart takes 0.5 s.
    /// </summary>
    public class LD2420 : HiLinkRadar
    {
        public LD2420(IMachine machine, IUART uart = null) : base(machine, uart, 5)
        {
            Out = new GPIO();
            FactoryDefaults();
            Reset();
        }

        public GPIO Out { get; }

        /// <summary>The target's distance, cm.</summary>
        public int Distance { get; set; } = 150;

        /// <summary>The target's energy (0 = nobody).</summary>
        public int Energy { get; set; }

        public int GateSize { get; set; } = 70;

        /// <summary>0x64 simple, 0x04 energy, 0x00 debug.</summary>
        public int SystemMode { get; private set; }
        public int MinGate { get; private set; }
        public int MaxGate { get; private set; }
        public int HoldTime { get; private set; }
        public bool Present { get; private set; }

        public int TriggerThreshold(int gate) => trigger[Math.Max(0, Math.Min(15, gate))];
        public int HoldThreshold(int gate) => hold[Math.Max(0, Math.Min(15, gate))];

        public override void Reset()
        {
            Present = false;
            detected = false;
            holdUntil = -1;
            Out?.Unset();
            base.Reset();
        }

        protected override void Command(int word, byte[] v)
        {
            switch(word)
            {
            case 0x00FF:
                ConfigMode = true;
                Ack(word, 0, 0x02, 0x00);
                break;
            case 0x00FE:
                ConfigMode = false;
                Ack(word, 0);
                break;
            case 0x0000:
            {
                var text = Encoding.ASCII.GetBytes(Firmware);
                var r = new List<byte> { (byte)text.Length, 0x00 };
                r.AddRange(text);
                Ack(word, 0, r.ToArray());
                break;
            }
            case 0x0007:
            {
                var ok = v.Length >= 6 && v.Length % 6 == 0;
                for(var i = 0; ok && i + 5 < v.Length; i += 6)
                {
                    ok = SetParameter(U16(v, i), U32(v, i + 2));
                }
                Ack(word, ok ? 0 : 1);
                break;
            }
            case 0x0008:
            {
                var r = new List<byte>();
                var ok = v.Length >= 2;
                for(var i = 0; ok && i + 1 < v.Length; i += 2)
                {
                    var value = GetParameter(U16(v, i));
                    if(value < 0)
                    {
                        ok = false;
                        break;
                    }
                    r.AddRange(BitConverter.GetBytes((uint)value));
                }
                if(ok)
                {
                    Ack(word, 0, r.ToArray());
                }
                else
                {
                    Ack(word, 1);
                }
                break;
            }
            case 0x0012:
            {
                var p = U16(v, 0);
                var value = U32(v, 2);
                var ok = p == 0 && (value == 0x64 || value == 0x04 || value == 0x00);
                if(ok)
                {
                    SystemMode = value;
                }
                Ack(word, ok ? 0 : 1);
                break;
            }
            case 0x0013:
                if(U16(v, 0) == 0)
                {
                    Ack(word, 0, (byte)SystemMode, 0, 0, 0);
                }
                else
                {
                    Ack(word, 1);
                }
                break;
            case 0x0011:
            {
                var text = Encoding.ASCII.GetBytes("LD2420SN0001");
                var r = new List<byte> { (byte)text.Length, 0x00 };
                r.AddRange(text);
                Ack(word, 0, r.ToArray());
                break;
            }
            case 0x0001:
                Ack(word, 0);
                break;
            case 0x0002:
            {
                var r = new List<byte>();
                for(var i = 0; i + 1 < v.Length; i += 2)
                {
                    r.Add(0);
                    r.Add(0);
                }
                Ack(word, 0, r.ToArray());
                break;
            }
            case 0x0068:
                Restart(0.001);
                break;
            default:
                this.Log(LogLevel.Warning, "LD2420: unknown command word {0:X4}", word);
                Ack(word, 1);
                break;
            }
        }

        protected override void Report()
        {
            Measure();
            if(SystemMode == 0x64)
            {
                var text = Present ? $"ON\r\nRange {Distance}\r\n" : "OFF\r\n";
                Frames++;
                Send(Encoding.ASCII.GetBytes(text), 0);
            }
            else if(SystemMode == 0x04)
            {
                var body = new List<byte> { (byte)(Present ? 1 : 0) };
                var d = Present ? Distance : 0;
                body.Add((byte)d);
                body.Add((byte)(d >> 8));
                var g = Gate;
                for(var i = 0; i < 16; i++)
                {
                    var e = Energy > 0 && i == g ? Math.Min(0xFFFF, Energy) : 0;
                    body.Add((byte)e);
                    body.Add((byte)(e >> 8));
                }
                Frames++;
                Send(Frame(EnergyHeader, body, EnergyEnd), 0);
            }
        }

        private int Gate => Math.Min(15, Math.Max(0, Distance) / Math.Max(1, GateSize));

        private void Measure()
        {
            var g = Gate;
            var inRange = Energy > 0 && g >= MinGate && g <= MaxGate;
            var now = PartTime.Now(machine);
            if(inRange && (Energy > trigger[g] || (detected && Energy > hold[g])))
            {
                detected = true;
                holdUntil = now + HoldTime;
            }
            else
            {
                detected = false;
            }
            Present = detected || now < holdUntil;
            Out.Set(Present);
        }

        private bool SetParameter(int address, int value)
        {
            if(address == 0x0000 && value >= 0 && value <= 15)
            {
                MinGate = value;
            }
            else if(address == 0x0001 && value >= 0 && value <= 15)
            {
                MaxGate = value;
            }
            else if(address == 0x0004 && value >= 0 && value <= 65535)
            {
                HoldTime = value;
            }
            else if(address >= 0x0010 && address <= 0x001F)
            {
                trigger[address - 0x0010] = value;
            }
            else if(address >= 0x0020 && address <= 0x002F)
            {
                hold[address - 0x0020] = value;
            }
            else
            {
                return false;
            }
            return true;
        }

        private int GetParameter(int address)
        {
            switch(address)
            {
            case 0x0000: return MinGate;
            case 0x0001: return MaxGate;
            case 0x0004: return HoldTime;
            }
            if(address >= 0x0010 && address <= 0x001F)
            {
                return trigger[address - 0x0010];
            }
            if(address >= 0x0020 && address <= 0x002F)
            {
                return hold[address - 0x0020];
            }
            return -1;
        }

        private void FactoryDefaults()
        {
            SystemMode = 0x64;
            MinGate = 1;
            MaxGate = 12;
            HoldTime = 120;
            Array.Copy(new[] { 60000, 30000, 400, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250 }, trigger, 16);
            Array.Copy(new[] { 40000, 20000, 200, 200, 200, 200, 200, 150, 150, 100, 100, 100, 100, 100, 100, 100 }, hold, 16);
        }

        private const string Firmware = "v1.5.5";
        private static readonly byte[] EnergyHeader = { 0xF4, 0xF3, 0xF2, 0xF1 };
        private static readonly byte[] EnergyEnd = { 0xF8, 0xF7, 0xF6, 0xF5 };

        private readonly int[] trigger = new int[16];
        private readonly int[] hold = new int[16];
        private bool detected;
        private double holdUntil;
    }
}
