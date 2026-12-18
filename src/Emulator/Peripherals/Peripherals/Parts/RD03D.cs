//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Ai-Thinker RD-03D 24 GHz multi-target tracking radar: the report frame of the <see cref="LD2450"/> (AA FF 03 00, three
    /// targets of x, y (mm), speed (cm/s) in sign-and-magnitude form - bit 15 set for a positive value - and the distance
    /// resolution (mm), then 55 CC; an empty slot is all zeros), 256000 8N1, the Hi-Link command framing (FD FC FB FA,
    /// length, command word, value, 04 03 02 01). Difference from the LD2450: single-target (0x0080) and multi-target
    /// (0x0090) tracking are taken outside configuration mode and acknowledged (ESPHome's rd03d component and the
    /// Arduino_RD-03D library send them alone; that library waits for an answer ending in 04 03 02 01), and the module
    /// starts in single-target mode.
    /// Sources: ESPHome rd03d.cpp (frame, header/footer, decoding, mode commands), mvendert/Arduino_RD-03D (frame
    /// layout, units, mode command answered, single-target default), a Hackaday STM32 project (256000 8N1, the two
    /// mode commands' bytes, an example frame with resolution 0x0168 = 360 mm, single-target default), ESPHome's
    /// RD-03D page (x left negative/right positive, y forward, speed positive moving away).
    /// Not in the sources, so chosen here: the answer to a mode command (status 0, as the Hi-Link modules), the
    /// resolution value 360 mm (the example frame's), every other behaviour as the tree's <see cref="LD2450"/> (report
    /// rate, configuration commands, zone filter); ESPHome's page calls the default mode "typically multi-target" - the
    /// other two sources say single, which is used here.
    /// </summary>
    public class RD03D : LD2450
    {
        public RD03D(IMachine machine, IUART uart = null) : base(machine, null)
        {
            this.uart = uart;
            Resolution = 360;
            SetMultiTarget(false);
            if(uart != null)
            {
                uart.CharReceived += FromMcu;
                CharReceived += ToMcu;
            }
        }

        public override void Reset()
        {
            base.Reset();
            realConfig = false;
        }

        protected override void Command(int word, byte[] value)
        {
            base.Command(word, value);
            if(word == 0x00FF)
            {
                realConfig = true;
            }
            else if(word == 0x00FE)
            {
                realConfig = false;
            }
            else if(word == 0x00A2)
            {
                // factory default of the RD-03D: single target (the A2 answer, queued first, still goes out)
                filter.Enqueue(14);
                SetMultiTarget(false);
            }
        }

        private void FromMcu(byte b)
        {
            // the mode commands are taken in any state: open the base class's gate while the byte is parsed
            pendingWord = Track(b);
            var open = pendingWord == 0x0080 || pendingWord == 0x0090;
            ConfigMode = realConfig || open;
            WriteChar(b);
            ConfigMode = realConfig;
        }

        private void ToMcu(byte b)
        {
            if(filter.Count > 0)
            {
                var n = filter.Dequeue();
                if(n > 1 || n < -1)
                {
                    var rest = n > 0 ? n - 1 : n + 1;
                    var q = new System.Collections.Generic.Queue<int>();
                    q.Enqueue(rest);
                    while(filter.Count > 0)
                    {
                        q.Enqueue(filter.Dequeue());
                    }
                    filter = q;
                }
                if(n < 0)
                {
                    return;
                }
            }
            if(uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
            {
                return;
            }
            uart.WriteChar(b);
        }

        // follows the command frame to know its word by the time its last byte comes
        private int Track(byte b)
        {
            if(pos < 4)
            {
                pos = b == Header[pos] ? pos + 1 : (b == Header[0] ? 1 : 0);
                word = -1;
                return -1;
            }
            frame[pos < frame.Length ? pos : frame.Length - 1] = b;
            pos++;
            if(pos == 8)
            {
                word = frame[6] | (frame[7] << 8);
            }
            var length = frame[4] | (frame[5] << 8);
            if(pos >= 6 && (length < 2 || length > 100))
            {
                pos = 0;
                return -1;
            }
            if(pos >= 8 && pos == 10 + length)
            {
                pos = 0;
                return word;
            }
            return pos >= 8 ? word : -1;
        }

        private void SetMultiTarget(bool on)
        {
            // the base class answers every command: that answer (14 bytes) is not sent to the MCU
            filter.Enqueue(-14);
            base.Command(on ? 0x0090 : 0x0080, new byte[0]);
        }

        private readonly IUART uart;
        private readonly byte[] frame = new byte[110];
        private int pos, word, pendingWord;
        // the next bytes to the MCU: n > 0 pass n bytes, n < 0 drop -n bytes
        private System.Collections.Generic.Queue<int> filter = new System.Collections.Generic.Queue<int>();
        private bool realConfig;
    }
}
