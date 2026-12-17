//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Benewake TF-Luna lidar (0.2-8 m), from the SJ-PM-TF-Luna A03 product manual. UART mode (pin 5 open or
    /// 3.3 V): 115200 8N1, the 9-byte frames and commands of <see cref="BenewakeLidar"/>; the commands it answers:
    /// 01 version (bytes 3..5 revision, minor, major), 02 soft reset (status 0), 03 frame rate (0 = trigger mode),
    /// 04 trigger (answered with a data frame), 05 output format (1 cm, 2 PIX, 6 mm), 06 baud rate, 07 output on/off,
    /// 08 checksum check of the commands on/off (off by default: any checksum is accepted), 0B I2C address,
    /// 10 restore defaults (status 0), 11 save (status 0), 12 14-byte bar code, 22 amplitude threshold (x10, default
    /// 100) and dummy distance (default 0), 35 power saving frame rate, 3A distance limits (default 0..800 cm) with
    /// silence, 3F read a setting by ID. I2C mode (pin 5 grounded: <c>i2c: true</c>, register the part on the I2C
    /// bus at 0x10): the register table of appendix III - 0x00..0x0C distance (cm), amplitude, temperature
    /// (0.01 C), tick (ms), error, version revision/minor/major; 0x10..0x1D the bar code; 0x20 save (write 1),
    /// 0x21 reboot (write 2), 0x22 address, 0x23 mode (0 continuous, 1 trigger), 0x24 one-shot trigger (write 1),
    /// 0x25 LiDAR off (1), 0x26..0x27 frame rate, 0x28 power saving, 0x29 restore (write 1), 0x2A..0x31 amplitude
    /// threshold, dummy distance, minimum and maximum distance. Register writes auto-increment the address; reads
    /// return the measurement taken when the read starts (trigger mode: the last triggered one).
    /// Not in the manual, chosen here: the firmware version (3.3.0), the bar code and the ERROR register (0); the
    /// on/off output mode (3B, pin 6), the 32-byte, ID-0 and 8-byte formats and the low-sample-rate mode (3E)
    /// are accepted but not modelled.
    /// </summary>
    public class TFLuna : BenewakeLidar
    {
        public TFLuna(IMachine machine, IUART uart = null, bool i2c = false, uint baud = 115200) : base(machine, uart, i2c, baud)
        {
            Reset();
        }

        public string BarCode { get; set; } = "LUNA0000000001";

        public override void Reset()
        {
            base.Reset();
            reg = 0;
            snapshot = null;
        }

        protected override Settings Factory()
        {
            return new Settings { Baud = (int)defaultBaud, MaxDist = 800, AmpThreshold = 10, DummyDist = 0 };
        }

        protected override byte[] Version => new byte[] { 0, 3, 3 };

        protected override byte[] Command(byte id, byte[] p, out bool handled)
        {
            switch(id)
            {
            case 0x08:
                handled = true;
                if(p.Length >= 1)
                {
                    current.ChecksumCheck = p[0] != 0;
                }
                return new[] { (byte)(current.ChecksumCheck ? 1 : 0) };
            case 0x12:
                handled = true;
                return Encoding.ASCII.GetBytes((BarCode + "              ").Substring(0, 14));
            case 0x3A:
                handled = true;
                if(p.Length >= 5)
                {
                    current.MinDist = p[0] | (p[1] << 8);
                    current.MaxDist = p[2] | (p[3] << 8);
                    current.Silence = p[4] == 1;
                }
                return new[] { (byte)current.MinDist, (byte)(current.MinDist >> 8), (byte)current.MaxDist, (byte)(current.MaxDist >> 8), (byte)(current.Silence ? 1 : 0) };
            case 0x3F:
                handled = true;
                if(p.Length >= 1 && p[0] != 0x3F)
                {
                    // the answer of the setting's own command (with no payload: a query)
                    var a = Command(p[0], new byte[0], out var ok);
                    if(ok && a != null)
                    {
                        var r = new byte[a.Length + 1];
                        r[0] = p[0];
                        Array.Copy(a, 0, r, 1, a.Length);
                        return r;
                    }
                }
                return null;
            case 0x14:
            case 0x31:
            case 0x3B:
            case 0x3E:
                handled = true;
                this.Log(LogLevel.Warning, "TF-Luna command {0:X2} is not modelled", id);
                return null;
            default:
                return base.Command(id, p, out handled);
            }
        }

        // I2C register interface (appendix III)
        public override void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            reg = data[0];
            snapshot = null;
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(reg++, data[i]);
            }
        }

        public override byte[] Read(int count = 1)
        {
            if(snapshot == null)
            {
                snapshot = Registers();
            }
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = reg < snapshot.Length ? snapshot[reg] : (byte)0;
                reg++;
            }
            return r;
        }

        public override void FinishTransmission()
        {
            snapshot = null;
        }

        private byte[] Registers()
        {
            var r = new byte[0x40];
            int d, a, t, tick;
            if(current.FrameRate == 0 || registerMode == 1)
            {
                // trigger mode: the last triggered measurement
                d = trig.d;
                a = trig.a;
                t = trig.t;
                tick = trig.tick;
            }
            else
            {
                d = ReportedDistance(false, out _);
                a = Math.Max(0, Math.Min(0xFFFF, Amplitude));
                t = (int)Math.Round(Temperature * 100);
                tick = TimestampMs;
            }
            if(!lidarOn)
            {
                d = 0;
                a = 0;
            }
            Put(r, 0x00, d);
            Put(r, 0x02, a);
            Put(r, 0x04, t);
            Put(r, 0x06, tick);
            Put(r, 0x08, 0);
            r[0x0A] = Version[0];
            r[0x0B] = Version[1];
            r[0x0C] = Version[2];
            var sn = Encoding.ASCII.GetBytes((BarCode + "              ").Substring(0, 14));
            Array.Copy(sn, 0, r, 0x10, 14);
            r[0x22] = (byte)current.I2CAddress;
            r[0x23] = (byte)registerMode;
            r[0x25] = (byte)(lidarOn ? 0 : 1);
            Put(r, 0x26, current.FrameRate);
            r[0x28] = (byte)(current.LowPower > 0 ? 1 : 0);
            Put(r, 0x2A, current.AmpThreshold * 10);
            Put(r, 0x2C, current.DummyDist);
            Put(r, 0x2E, current.MinDist);
            Put(r, 0x30, current.MaxDist);
            return r;
        }

        private static void Put(byte[] r, int at, int v)
        {
            r[at] = (byte)v;
            r[at + 1] = (byte)(v >> 8);
        }

        private void WriteRegister(int address, byte v)
        {
            switch(address)
            {
            case 0x20:
                if(v == 1)
                {
                    saved = current.Copy();
                }
                break;
            case 0x21:
                if(v == 2)
                {
                    PowerUp();
                    registerMode = current.FrameRate == 0 ? 1 : 0;
                }
                break;
            case 0x22:
                if(v >= 0x08 && v <= 0x77)
                {
                    current.I2CAddress = v;
                }
                break;
            case 0x23:
                registerMode = v & 1;
                break;
            case 0x24:
                if(v == 1)
                {
                    trig = (ReportedDistance(false, out _), Math.Max(0, Math.Min(0xFFFF, Amplitude)), (int)Math.Round(Temperature * 100), TimestampMs);
                }
                break;
            case 0x25:
                lidarOn = v == 0;
                break;
            case 0x26:
                current.FrameRate = (current.FrameRate & 0xFF00) | v;
                break;
            case 0x27:
                current.FrameRate = (current.FrameRate & 0xFF) | (v << 8);
                break;
            case 0x28:
                current.LowPower = v;
                break;
            case 0x29:
                if(v == 1)
                {
                    saved = Factory();
                    current = saved.Copy();
                }
                break;
            case 0x2A:
                ampThrRaw = (ampThrRaw & 0xFF00) | v;
                current.AmpThreshold = ampThrRaw / 10;
                break;
            case 0x2B:
                ampThrRaw = (ampThrRaw & 0xFF) | (v << 8);
                current.AmpThreshold = ampThrRaw / 10;
                break;
            case 0x2C:
                current.DummyDist = (current.DummyDist & 0xFF00) | v;
                break;
            case 0x2D:
                current.DummyDist = (current.DummyDist & 0xFF) | (v << 8);
                break;
            case 0x2E:
                current.MinDist = (current.MinDist & 0xFF00) | v;
                break;
            case 0x2F:
                current.MinDist = (current.MinDist & 0xFF) | (v << 8);
                break;
            case 0x30:
                current.MaxDist = (current.MaxDist & 0xFF00) | v;
                break;
            case 0x31:
                current.MaxDist = (current.MaxDist & 0xFF) | (v << 8);
                break;
            default:
                this.Log(LogLevel.Warning, "TF-Luna: write to read-only or reserved register 0x{0:X2}", address);
                break;
            }
        }

        private int reg;
        private int registerMode;
        private int ampThrRaw = 100;
        private bool lidarOn = true;
        private byte[] snapshot;
        private (int d, int a, int t, int tick) trig;
    }
}
