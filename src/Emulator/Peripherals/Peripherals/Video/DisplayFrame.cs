//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.Video
{
    /// <summary>A display whose picture <see cref="DisplayFrame"/> can serve.</summary>
    public interface IDisplayFrameSource : IPeripheral
    {
        int FrameWidth { get; }

        int FrameHeight { get; }

        /// <summary>True: <see cref="RenderFrame"/> returns one grey byte per pixel; false: R, G, B per pixel.</summary>
        bool FrameIsGrey { get; }

        /// <summary>The picture the panel shows now, row major.</summary>
        byte[] RenderFrame();
    }

    /// <summary>
    /// Serves the picture of a display (an <see cref="IDisplayFrameSource"/> or any <see cref="AutoRepaintingVideo"/>)
    /// on the system bus, so a co-simulation front end can read it through the External Control API like memory.
    /// Nothing is copied while nobody reads: reading the change counter renders the picture and counts it as a new
    /// frame when it differs from the previous one. Firmware has no reason to touch it; place it at an address the
    /// platform does not use.
    /// <code>
    /// oledFrame: Video.DisplayFrame @ sysbus 0xF0000000
    ///     source: oled
    ///     tint: 0x40C8FF      // colour of a lit pixel of a monochrome or grey panel (0xRRGGBB)
    /// </code>
    /// Layout (little-endian words): 0x00 magic "DSPF", 0x04 width, 0x08 height, 0x0C format (0 = grey, 8 bits per
    /// pixel; 2 = RGB, 24 bits), 0x10 change counter (reading it refreshes the picture), 0x14 tint, 0x18 bytes of
    /// pixel data, 0x20 the pixels.
    /// </summary>
    public class DisplayFrame : IDoubleWordPeripheral, IBytePeripheral, IWordPeripheral, IKnownSize
    {
        public DisplayFrame(IPeripheral source, uint tint = 0xFFFFFF)
        {
            if(!(source is IDisplayFrameSource) && !(source is AutoRepaintingVideo))
            {
                throw new ConstructionException($"{source} is not a display (IDisplayFrameSource or AutoRepaintingVideo)");
            }
            this.source = source;
            this.tint = tint & 0xFFFFFF;
            Reset();
        }

        public void Reset()
        {
            pixels = new byte[0];
            width = height = 0;
            grey = true;
            changes = 0;
            lastHash = 0;
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset == 0x10 || pixels.Length == 0 && offset < HeaderSize)
            {
                Refresh();
            }
            switch(offset)
            {
            case 0x00:
                return Magic;
            case 0x04:
                return (uint)width;
            case 0x08:
                return (uint)height;
            case 0x0C:
                return grey ? 0u : 2u;
            case 0x10:
                return changes;
            case 0x14:
                return tint;
            case 0x18:
                return (uint)pixels.Length;
            }
            if(offset < HeaderSize)
            {
                return 0;
            }
            uint value = 0;
            for(var i = 0; i < 4; i++)
            {
                value |= (uint)ReadByte(offset + i) << (8 * i);
            }
            return value;
        }

        public byte ReadByte(long offset)
        {
            if(offset < HeaderSize)
            {
                return (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
            }
            var index = offset - HeaderSize;
            return index < pixels.Length ? pixels[index] : (byte)0;
        }

        public ushort ReadWord(long offset)
        {
            return (ushort)(ReadByte(offset) | (ReadByte(offset + 1) << 8));
        }

        public void WriteDoubleWord(long offset, uint value)
        {
        }

        public void WriteByte(long offset, byte value)
        {
        }

        public void WriteWord(long offset, ushort value)
        {
        }

        public long Size => 0x400000;

        private void Refresh()
        {
            byte[] frame;
            if(source is IDisplayFrameSource display)
            {
                width = display.FrameWidth;
                height = display.FrameHeight;
                grey = display.FrameIsGrey;
                frame = display.RenderFrame();
            }
            else
            {
                var video = (AutoRepaintingVideo)source;
                RawImageData shot;
                try
                {
                    shot = video.TakeScreenshot();
                }
                catch(RecoverableException)
                {
                    return;                                   // no picture yet
                }
                width = shot.Width;
                height = shot.Height;
                grey = false;
                frame = new byte[width * height * 3];
                var rgba = shot.Bytes;
                for(int i = 0, j = 0; i + 3 < rgba.Length && j + 2 < frame.Length; i += 4, j += 3)
                {
                    frame[j] = rgba[i];
                    frame[j + 1] = rgba[i + 1];
                    frame[j + 2] = rgba[i + 2];
                }
            }
            var hash = 14695981039346656037UL;                     // FNV-1a
            foreach(var b in frame)
            {
                hash = (hash ^ b) * 1099511628211UL;
            }
            hash ^= (ulong)width << 32 | (uint)height;
            if(hash != lastHash)
            {
                lastHash = hash;
                changes++;
            }
            pixels = frame;
        }

        private readonly IPeripheral source;
        private readonly uint tint;
        private byte[] pixels;
        private int width;
        private int height;
        private bool grey;
        private uint changes;
        private ulong lastHash;

        private const uint Magic = 0x46505344;                     // "DSPF"
        private const int HeaderSize = 0x20;
    }
}
