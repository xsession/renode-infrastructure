//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.IO;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.DMA;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Video
{
    /// <summary>
    /// STM32H7 digital camera interface (DCMI) with a camera that delivers frames of <see cref="FrameWidth"/> x
    /// <see cref="FrameHeight"/> pixels of <see cref="BytesPerPixel"/> bytes: CR (CAPTURE, CM snapshot/continuous, CROP,
    /// ENABLE), SR, RIS/IER/MIS/ICR (FRAME, VSYNC, LINE), CWSTRT/CWSIZE (crop), DR. Starting a capture streams the frame
    /// word by word through DR into the DMA (DMAMUX request <c>dmaChannel</c>, 75 on the H7) after
    /// <see cref="FrameMicroseconds"/>; a snapshot then clears CAPTURE and raises FRAME. The picture is
    /// <see cref="LoadImage"/>'s raw bytes, or a test pattern where byte n of the frame is n mod 251 (easy to check).
    /// </summary>
    public class STM32H7_DCMI : IDoubleWordPeripheral, IKnownSize
    {
        public STM32H7_DCMI(IMachine machine, IDMA dmaPeripheral = null, int dmaChannel = 75)
        {
            this.machine = machine;
            dma = dmaPeripheral;
            this.dmaChannel = dmaChannel;
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }

        public long Size => 0x400;

        public int FrameWidth { get; set; } = 320;

        public int FrameHeight { get; set; } = 240;

        public int BytesPerPixel { get; set; } = 2;

        public int FrameMicroseconds { get; set; } = 1000;

        /// <summary>Frames captured so far.</summary>
        public int Frames { get; private set; }

        /// <summary>Use a raw image file (frame bytes as the sensor sends them) instead of the test pattern.</summary>
        public void LoadImage(string path)
        {
            image = File.ReadAllBytes(path);
        }

        public void Reset()
        {
            cr = ris = ier = cwstrt = cwsize = dr = 0;
            Frames = 0;
            capturing = false;
            IRQ.Unset();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case 0x00: return cr;
            case 0x04: return capturing ? 0x2u : 0u;     // VSYNC while a frame runs
            case 0x08: return ris;
            case 0x0C: return ier;
            case 0x10: return ris & ier;
            case 0x20: return cwstrt;
            case 0x24: return cwsize;
            case 0x28: return dr;
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case 0x00:
            {
                var start = (value & 1) != 0 && (cr & 1) == 0;
                cr = value;
                if(start && (cr & (1u << 14)) != 0)
                {
                    StartCapture();
                }
                break;
            }
            case 0x0C: ier = value & 0x1F; Update(); break;
            case 0x14: ris &= ~value; Update(); break;
            case 0x20: cwstrt = value; break;
            case 0x24: cwsize = value; break;
            }
        }

        private void StartCapture()
        {
            if(capturing)
            {
                return;
            }
            capturing = true;
            machine.ScheduleAction(TimeInterval.FromMicroseconds((ulong)Math.Max(1, FrameMicroseconds)), _ => Frame());
        }

        private void Frame()
        {
            capturing = false;
            if((cr & 1) == 0)
            {
                return;     // stopped meanwhile
            }
            var bytes = FrameBytes();
            for(var i = 0; i + 3 < bytes.Length; i += 4)
            {
                dr = BitConverter.ToUInt32(bytes, i);
                dma?.RequestTransfer(dmaChannel);
            }
            Frames++;
            ris |= 0x01 | 0x08;     // FRAME, VSYNC
            if((cr & 2) != 0)
            {
                cr &= ~1u;          // snapshot: one frame
            }
            else
            {
                StartCapture();
            }
            Update();
        }

        private byte[] FrameBytes()
        {
            int width = FrameWidth * BytesPerPixel, height = FrameHeight, x0 = 0, y0 = 0;
            if((cr & 4) != 0)       // crop: CWSIZE counts pixel clocks per line (minus one) and lines (minus one)
            {
                x0 = (int)(cwstrt & 0x3FFF);
                y0 = (int)(cwstrt >> 16 & 0x1FFF);
                width = (int)(cwsize & 0x3FFF) + 1;
                height = (int)(cwsize >> 16 & 0x3FFF) + 1;
            }
            var b = new byte[width * height];
            for(var y = 0; y < height; y++)
            {
                for(var x = 0; x < width; x++)
                {
                    var n = (y + y0) * FrameWidth * BytesPerPixel + x + x0;
                    b[y * width + x] = image != null ? (n < image.Length ? image[n] : (byte)0) : (byte)(n % 251);
                }
            }
            return b;
        }

        private void Update()
        {
            IRQ.Set((ris & ier) != 0);
        }

        private readonly IMachine machine;
        private readonly IDMA dma;
        private readonly int dmaChannel;
        private byte[] image;
        private uint cr, ris, ier, cwstrt, cwsize, dr;
        private bool capturing;
    }
}
