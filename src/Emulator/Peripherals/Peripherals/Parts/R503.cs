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
    /// Grow R503 capacitive fingerprint module (R503 / R503-M22 user manual V1.4.1): the packet protocol and
    /// instruction set of the <see cref="AS608"/> (EF 01, address, PID, length, content, sum; Aura LED 0x35 with
    /// control 1 breathing, 2 flashing, 3 on, 4 off, 5 gradually on, 6 gradually off and colours 1 red, 2 blue,
    /// 3 purple, 4 green, 5 yellow, 6 cyan, 7 white), with the R503's values: library of 200 templates, security level 3,
    /// 57600 bps (N = 6), packet size 128 bytes, address FFFFFFFF, password 0; about 50 ms after power-up (and after
    /// SoftRst) it is ready and sends one byte 0x55. R503 instructions added here: 0x3C ReadProdInfo (50 bytes: module
    /// model 16 ASCII, batch 4, serial 8, hardware version 2, sensor model 8, sensor width 2, height 2, template size 2,
    /// template total 2, reserved 4; numbers big-endian, strings padded with 0), 0x3D SoftRst, 0x36 CheckSensor,
    /// 0x40 HandShake, 0x1F ReadIndexTable (page 0-3: 32 bytes, bit n of byte k = template 8k + n stored).
    /// Sensor 192 x 192 pixels, template 1536 bytes (manual). The manual's ReadProdInfo length field (0x0031) does not
    /// match its 50-byte field list; the answer here carries the 50 bytes.
    /// Kept from the <see cref="AS608"/> model, where the R503 manual differs: ReadSysPara reports system identifier
    /// 0x0009 (the R503 manual: fixed 0x0000), UpChar / UpImage sizes are the AS608's.
    /// Not given by the manual and chosen here: the ReadProdInfo strings other than the model ("R503"; batch, serial
    /// and sensor model are left empty, hardware version 1.0), GetAlgVer / GetFwVer / AutoEnroll / AutoIdentify are
    /// not modelled (answered 01 like other unknown instructions). The touch (WAKEUP) output is not modelled.
    /// </summary>
    public class R503 : AS608, IUART
    {
        public R503(IMachine machine, IUART uart = null) : base(machine, null, 200)
        {
            this.machine = machine;
            this.uart = uart;
            base.CharReceived += Out;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            StartupTime = 0.05;
            Reset();
        }

        [field: Transient]
        public new event Action<byte> CharReceived;

        public int SoftResets { get; private set; }

        public new void Reset()
        {
            base.Reset();
            pending.Clear();
            readyAt = PartTime.Now(machine) + StartupTime;
            var g = ++generation;
            // ready after about 50 ms: the module sends 0x55
            PartTime.After(machine, 0.05, () =>
            {
                if(g == generation)
                {
                    Out(0x55);
                }
            });
        }

        public new void WriteChar(byte value)
        {
            // collect a whole packet: R503-only instructions are answered here, everything else goes to the AS608 model
            if(pending.Count == 0 && value != 0xEF)
            {
                base.WriteChar(value);
                return;
            }
            pending.Add(value);
            if(pending.Count == 2 && value != 0x01)
            {
                Flush();
                return;
            }
            if(pending.Count < 9)
            {
                return;
            }
            var length = pending[7] << 8 | pending[8];
            if(length < 2 || length > 258)
            {
                Flush();
                return;
            }
            if(pending.Count < 9 + length)
            {
                return;
            }
            var p = pending.ToArray();
            var address = (uint)(p[2] << 24 | p[3] << 16 | p[4] << 8 | p[5]);
            var sum = 0;
            for(var i = 6; i < 7 + length; i++)
            {
                sum += p[i];
            }
            var ok = address == Address && p[6] == 0x01 && length >= 3 && (sum & 0xFFFF) == (p[7 + length] << 8 | p[8 + length])
                && PartTime.Now(machine) >= readyAt;
            if(ok && Own(p[9], p, length))
            {
                pending.Clear();
                return;
            }
            Flush();
        }

        private void Flush()
        {
            var b = pending.ToArray();
            pending.Clear();
            foreach(var x in b)
            {
                base.WriteChar(x);
            }
        }

        private bool Own(byte instruction, byte[] p, int length)
        {
            switch(instruction)
            {
            case 0x3C: // ReadProdInfo
            {
                var r = new byte[51];
                Encoding.ASCII.GetBytes("R503").CopyTo(r, 1);
                r[29] = 1;                  // hardware version 1.0
                r[39] = 0; r[40] = 192;     // sensor width
                r[41] = 0; r[42] = 192;     // sensor height
                r[43] = 1536 >> 8; r[44] = 1536 & 0xFF;
                r[45] = 0; r[46] = (byte)Capacity;
                Answer(r);
                return true;
            }
            case 0x3D: // SoftRst
                SoftResets++;
                Answer(new byte[] { 0x00 });
                PartTime.After(machine, ReplyLatency + 0.001, () => Reset());
                return true;
            case 0x36: // CheckSensor
            case 0x40: // HandShake
                Answer(new byte[] { 0x00 });
                return true;
            case 0x1F: // ReadIndexTable
            {
                var page = length > 3 ? p[10] : 0;
                if(page > 3)
                {
                    Answer(new byte[] { 0x0B });
                    return true;
                }
                var r = new byte[33];
                for(var i = 0; i < 256; i++)
                {
                    if(TemplateAt(page * 256 + i) != 0)
                    {
                        r[1 + i / 8] |= (byte)(1 << (i % 8));
                    }
                }
                Answer(r);
                return true;
            }
            }
            return false;
        }

        private void Answer(byte[] content)
        {
            var p = new byte[11 + content.Length];
            p[0] = 0xEF;
            p[1] = 0x01;
            p[2] = (byte)(Address >> 24);
            p[3] = (byte)(Address >> 16);
            p[4] = (byte)(Address >> 8);
            p[5] = (byte)Address;
            p[6] = 0x07;
            var length = content.Length + 2;
            p[7] = (byte)(length >> 8);
            p[8] = (byte)length;
            content.CopyTo(p, 9);
            var sum = 0;
            for(var i = 6; i < 9 + content.Length; i++)
            {
                sum += p[i];
            }
            p[9 + content.Length] = (byte)(sum >> 8);
            p[10 + content.Length] = (byte)sum;
            var g = generation;
            PartTime.After(machine, ReplyLatency, () =>
            {
                if(g != generation)
                {
                    return;
                }
                foreach(var b in p)
                {
                    Out(b);
                }
            });
        }

        private void Out(byte b)
        {
            if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
            {
                return;
            }
            uart?.WriteChar(b);
            CharReceived?.Invoke(b);
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> pending = new List<byte>();
        private int generation;
        private double readyAt;
    }
}
