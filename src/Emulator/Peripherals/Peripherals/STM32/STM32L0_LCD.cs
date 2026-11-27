//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// STM32L0/L1 segment LCD controller (RM0367 §24): CR (LCDEN, VSEL, DUTY, BIAS, MUX_SEG, BUFEN), FCR (PS, DIV,
    /// BLINK, BLINKF, CC, DEAD, PON, UDDIE, SOFIE, HD), SR (ENS, SOF, UDR, UDD, RDY, FCRSF), CLR and LCD_RAM
    /// (COM0-7 × 2 words, 32+12 segments). Enabling sets ENS and RDY; FCR writes set FCRSF (the HAL waits for it).
    /// UDR copies LCD_RAM to the display at the next frame, then UDD is raised (IRQ with UDDIE) and UDR clears.
    /// SOF is raised every frame (frame rate from PS/DIV and the duty at <see cref="LcdClockHz"/>; at least 1 ms).
    /// The shown segments are read with <see cref="Segment"/> or dumped with <see cref="Dump"/> (one row per COM).
    /// </summary>
    public class STM32L0_LCD : IDoubleWordPeripheral, IKnownSize
    {
        public STM32L0_LCD(IMachine machine, long lcdClockHz = 32768)
        {
            this.machine = machine;
            LcdClockHz = lcdClockHz;
            IRQ = new GPIO();
            Reset();
        }

        public void Reset()
        {
            token++;
            cr = fcr = sr = 0;
            Array.Clear(ram, 0, ram.Length);
            Array.Clear(shown, 0, shown.Length);
            Updates = 0;
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return cr;
            case 0x04: return fcr;
            case 0x08: return sr;
            }
            if(offset >= 0x14 && offset < 0x54)
            {
                return ram[(offset - 0x14) / 4];
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
                cr = value & 0x1FF;
                if((cr & 1) != 0)
                {
                    sr |= Ens | Rdy;
                    StartFrames();
                }
                else
                {
                    sr &= ~(Ens | Rdy);
                    token++;
                }
                return;
            case 0x04:
                fcr = value & 0x03FFFFFB;
                sr |= Fcrsf;
                Update();
                return;
            case 0x08:
                if((value & Udr) != 0 && (sr & Udr) == 0)
                {
                    sr |= Udr;
                    if((cr & 1) == 0)
                    {
                        // display disabled: the RAM is copied at once (RM: UDD is set when LCDEN=0)
                        LatchRam();
                    }
                }
                return;
            case 0x0C:
                sr &= ~(value & (Sof | Udd));
                Update();
                return;
            }
            if(offset >= 0x14 && offset < 0x54)
            {
                if((sr & Udr) != 0)
                {
                    return; // LCD_RAM is write-protected while an update request is pending
                }
                ram[(offset - 0x14) / 4] = value;
                return;
            }
            this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
        }

        /// <summary>Segment <paramref name="seg"/> (0-43) of common <paramref name="com"/> (0-7) as shown.</summary>
        public bool Segment(int com, int seg)
        {
            var w = shown[com * 2 + seg / 32];
            return (w & (1u << (seg % 32))) != 0;
        }

        /// <summary>The shown segments as text: one line per COM of the duty, '#' on, '.' off, 44 segments.</summary>
        public string Dump()
        {
            var sb = new StringBuilder();
            for(var com = 0; com < Commons; com++)
            {
                sb.AppendFormat("COM{0} ", com);
                for(var seg = 0; seg < 44; seg++)
                {
                    sb.Append(Segment(com, seg) ? '#' : '.');
                }
                sb.Append('\n');
            }
            return sb.ToString();
        }

        /// <summary>Raw shown COM words (2 per COM).</summary>
        public uint[] ShownRam => (uint[])shown.Clone();

        /// <summary>Number of display updates (UDR served).</summary>
        public int Updates { get; private set; }

        public int Commons
        {
            get
            {
                switch((cr >> 2) & 7)
                {
                case 0: return 1;  // static
                case 1: return 2;
                case 2: return 3;
                case 3: return 4;
                default: return 8;
                }
            }
        }

        public bool Blinking => ((fcr >> 16) & 3) != 0;

        public long LcdClockHz { get; set; }

        public GPIO IRQ { get; }

        public long Size => 0x400;

        private double FrameSeconds()
        {
            var ps = 1 << (int)((fcr >> 22) & 0xF);
            var div = 16 + ((fcr >> 18) & 0xF);
            var ck = LcdClockHz / (double)(ps * div);
            var duty = Commons;
            return Math.Max(1e-3, duty / ck);
        }

        private void StartFrames()
        {
            token++;
            var t = token;
            Action<TimeInterval> frame = null;
            frame = _ =>
            {
                if(t != token)
                {
                    return;
                }
                sr |= Sof;
                if((sr & Udr) != 0)
                {
                    LatchRam();
                }
                Update();
                machine.ScheduleAction(TimeInterval.FromSeconds(FrameSeconds()), frame);
            };
            machine.ScheduleAction(TimeInterval.FromSeconds(FrameSeconds()), frame);
        }

        private void LatchRam()
        {
            Array.Copy(ram, shown, ram.Length);
            sr &= ~Udr;
            sr |= Udd;
            Updates++;
            Update();
        }

        private void Update()
        {
            var irq = ((fcr & 2) != 0 && (sr & Sof) != 0) || ((fcr & 8) != 0 && (sr & Udd) != 0);
            IRQ.Set(irq);
        }

        private const uint Ens = 1, Sof = 2, Udr = 4, Udd = 8, Rdy = 0x10, Fcrsf = 0x20;

        private readonly IMachine machine;
        private readonly uint[] ram = new uint[16];
        private readonly uint[] shown = new uint[16];
        private uint cr, fcr, sr;
        private int token;
    }
}
