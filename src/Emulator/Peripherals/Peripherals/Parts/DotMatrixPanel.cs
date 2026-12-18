//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Text;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The glass of a dot-matrix display with <see cref="MaxLevel"/> + 1 levels per dot (1 for monochrome panels, 15
    /// for 16-grey OLEDs): what every model of this kind offers for tests and for the frame viewer.
    /// <see cref="Level"/> is the level the glass shows at (x, y) now: light for OLEDs, dark (ink) for LCDs, as the
    /// model's summary says. <see cref="Pixel"/>, <see cref="LitPixels"/>, <see cref="LitIn"/>,
    /// <see cref="CountLevel"/>, <see cref="Render"/> and <see cref="RenderFrame"/> are built on it.
    /// </summary>
    public abstract class DotMatrixPanel : Video.IDisplayFrameSource
    {
        protected DotMatrixPanel(int width, int height)
        {
            Width = Math.Max(1, width);
            Height = Math.Max(1, height);
        }

        public int Width { get; }
        public int Height { get; }

        /// <summary>Highest level a dot can show (1: on/off).</summary>
        public virtual int MaxLevel => 1;

        public abstract void Reset();

        /// <summary>The level glass dot (x, y) shows, 0 to <see cref="MaxLevel"/>; called only inside the glass.</summary>
        protected abstract int Level(int x, int y);

        public int Pixel(int x, int y) => x < 0 || y < 0 || x >= Width || y >= Height ? 0 : Level(x, y);

        /// <summary>Dots of the glass that show a level above 0.</summary>
        public int LitPixels => LitIn(0, 0, Width, Height);

        public int LitIn(int x0, int y0, int w, int h)
        {
            var n = 0;
            for(var y = Math.Max(0, y0); y < Math.Min(Height, y0 + h); y++)
            {
                for(var x = Math.Max(0, x0); x < Math.Min(Width, x0 + w); x++)
                {
                    if(Level(x, y) > 0)
                    {
                        n++;
                    }
                }
            }
            return n;
        }

        /// <summary>Dots in the rectangle that show exactly <paramref name="level"/>.</summary>
        public int CountLevel(int x0, int y0, int w, int h, int level)
        {
            var n = 0;
            for(var y = Math.Max(0, y0); y < Math.Min(Height, y0 + h); y++)
            {
                for(var x = Math.Max(0, x0); x < Math.Min(Width, x0 + w); x++)
                {
                    if(Level(x, y) == level)
                    {
                        n++;
                    }
                }
            }
            return n;
        }

        public int FrameWidth => Width;
        public int FrameHeight => Height;
        public bool FrameIsGrey => true;

        /// <summary>One byte per dot, level scaled to 0-255.</summary>
        public virtual byte[] RenderFrame()
        {
            var frame = new byte[Width * Height];
            var max = Math.Max(1, MaxLevel);
            for(var y = 0; y < Height; y++)
            {
                for(var x = 0; x < Width; x++)
                {
                    frame[y * Width + x] = (byte)(Level(x, y) * 255 / max);
                }
            }
            return frame;
        }

        /// <summary>The glass as text, two rows per character ('▀', '▄', '█', ' '; a dot counts when its level is above 0).</summary>
        public string Render()
        {
            var sb = new StringBuilder();
            for(var y = 0; y < Height; y += 2)
            {
                for(var x = 0; x < Width; x++)
                {
                    var top = Level(x, y) > 0;
                    var bottom = y + 1 < Height && Level(x, y + 1) > 0;
                    sb.Append(top ? (bottom ? '█' : '▀') : (bottom ? '▄' : ' '));
                }
                sb.Append('\n');
            }
            return sb.ToString();
        }

        public void SaveRender(string path)
        {
            System.IO.File.WriteAllText(path, Render());
        }
    }
}
