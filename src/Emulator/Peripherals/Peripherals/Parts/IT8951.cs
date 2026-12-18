//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// ITE IT8951 e-paper timing controller with its glass (the 6 to 10.3 inch 16-grey e-paper HAT boards), seen from
    /// the host over SPI. Input 0 is RESET (low: reset; HRDY goes low and comes back <paramref name="bootTime"/> s after
    /// it rises), the <see cref="Hrdy"/> output is HRDY (high: the host interface is ready). Level 15 is black, 0 white.
    /// Facts: IT8951 data sheet (D version, V0.2.4.3, ITE), 7.4 host interface; the register addresses, the device
    /// information and VCOM commands and the update modes as open IT8951 drivers use them.
    /// <list type="bullet">
    /// <item>SPI packets (one chip select each, 16-bit words, MSB first): a preamble word, 6000h command (the command
    /// word follows), 0000h write (parameter or data words follow), 1000h read (a dummy word, then the controller
    /// sends data words). Command parameters come in write packets after the command.</item>
    /// <item>Commands: SYS_RUN 0001h, STANDBY 0002h, SLEEP 0003h, REG_RD 0010h (address, then a read packet),
    /// REG_WR 0011h (address, value, further values to the next addresses), LD_IMG 0020h (ARG) / LD_IMG_AREA 0021h
    /// (ARG, x, y, w, h) then pixel data words until LD_IMG_END 0022h, DPY_AREA 0034h (x, y, w, h, mode), DPY_BUF_AREA
    /// 0037h (x, y, w, h, mode, address low, high), VCOM 0039h (0: read, 1 or 2: write a value), GET_DEV_INFO 0302h
    /// (a read packet of 20 words: width, height, image buffer address low / high, 8 words firmware and 8 words LUT
    /// version text). Memory burst commands 0012h-0015h take their parameters; their data is not modelled.</item>
    /// <item>ARG: endian bit 8 (1: the two bytes of a data word swapped), bits per pixel [5:4] (0: 2, 1: 3, 2: 4, 3: 8),
    /// rotation [1:0] (only 0 is modelled; other rotations are counted in <see cref="RotatedLoads"/> and loaded as 0).
    /// A data word carries pixels from bit 0 up (data sheet figure 7-17); a pixel is kept with its bits on top of an
    /// 8-bit grey value (figure 7-16).</item>
    /// <item>Registers: any address keeps the value written; I80CPCR 0004h, LISAR 0208h / 020Ah, LUTAFSR 1224h reads
    /// non-zero while a display update runs.</item>
    /// <item>Display: the area takes the image memory after the mode's time: INIT (0) clears the glass to white,
    /// DU (1) and A2 (7) show black or white (grey below 80h is black), the other modes 16 levels (grey >> 4).</item>
    /// </list>
    /// The image memory is one buffer of the panel size at the image buffer address of the device information;
    /// LISAR and the DPY_BUF_AREA address are kept but do not move it.
    /// </summary>
    public class IT8951 : DotMatrixPanel, ISPIPeripheral, IGPIOReceiver
    {
        public IT8951(IMachine machine, int width = 1872, int height = 1404, int imageBufferAddress = 0x119F00,
            int vcom = 1500, double bootTime = 0.05) : base(width, height)
        {
            this.machine = machine;
            this.imageBufferAddress = imageBufferAddress;
            defaultVcom = vcom;
            this.bootTime = bootTime;
            Hrdy = new GPIO();
            memory = new byte[width * height];
            glass = new byte[width * height];
            for(var i = 0; i < memory.Length; i++)
            {
                memory[i] = 0xFF;
            }
            Reset();
        }

        public GPIO Hrdy { get; }
        public override int MaxLevel => 15;

        public bool Running { get; private set; }
        public bool Sleeping { get; private set; }
        public int Vcom { get; private set; }
        public int LastCommand { get; private set; }
        public int Commands { get; private set; }
        public int LoadedPixels { get; private set; }
        public int RotatedLoads { get; private set; }
        public int Updates { get; private set; }
        public int LastMode { get; private set; }
        public int LastBitsPerPixel { get; private set; }
        public bool UpdateRunning => updating;
        public int UnknownCommands { get; private set; }

        public int Register(int address) => registers.TryGetValue(address & 0xFFFF, out var v) ? v : 0;

        public override void Reset()
        {
            generation++;
            registers.Clear();
            Running = true;
            Sleeping = false;
            Vcom = defaultVcom;
            LastCommand = 0;
            Commands = 0;
            command = -1;
            args.Clear();
            loading = false;
            updating = false;
            readQueue.Clear();
            ResetPacket();
            Hrdy.Set();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            if(!value)
            {
                Reset();
                Hrdy.Unset();
                inReset = true;
            }
            else if(inReset)
            {
                inReset = false;
                var g = ++generation;
                PartTime.After(machine, bootTime, () =>
                {
                    if(g == generation)
                    {
                        Hrdy.Set();
                    }
                });
            }
        }

        public byte Transmit(byte b)
        {
            byte reply = 0;
            if(packet == Packet.Read && wordCount >= 1)
            {
                if(!haveHigh)
                {
                    current = readQueue.Count > 0 ? readQueue.Dequeue() : 0;
                    reply = (byte)(current >> 8);
                }
                else
                {
                    reply = (byte)current;
                }
            }
            if(!haveHigh)
            {
                high = b;
                haveHigh = true;
                return reply;
            }
            haveHigh = false;
            Word((high << 8) | b);
            return reply;
        }

        public void FinishTransmission()
        {
            ResetPacket();
        }

        private void ResetPacket()
        {
            packet = Packet.None;
            haveHigh = false;
            wordCount = 0;
        }

        private void Word(int w)
        {
            if(packet == Packet.None)
            {
                switch(w)
                {
                case 0x6000: packet = Packet.Command; break;
                case 0x0000: packet = Packet.Write; break;
                case 0x1000: packet = Packet.Read; break;
                default: packet = Packet.Ignore; break;
                }
                return;
            }
            wordCount++;
            switch(packet)
            {
            case Packet.Command:
                if(wordCount == 1)
                {
                    Command(w);
                }
                break;
            case Packet.Write:
                Argument(w);
                break;
            }
        }

        private void Command(int c)
        {
            Commands++;
            LastCommand = c;
            command = c;
            args.Clear();
            if(c != 0x0022)
            {
                loading = false;
            }
            switch(c)
            {
            case 0x0001:
                Running = true;
                Sleeping = false;
                break;
            case 0x0002: Running = false; break;
            case 0x0003:
                Running = false;
                Sleeping = true;
                break;
            case 0x0022:
                loading = false;
                break;
            case 0x0302:
                readQueue.Clear();
                readQueue.Enqueue(Width);
                readQueue.Enqueue(Height);
                readQueue.Enqueue(imageBufferAddress & 0xFFFF);
                readQueue.Enqueue((imageBufferAddress >> 16) & 0xFFFF);
                Text("SWv_0.1.", 8);
                Text("EMU_LUT", 8);
                break;
            case 0x0010: case 0x0011: case 0x0012: case 0x0013: case 0x0014: case 0x0015: case 0x0020: case 0x0021:
            case 0x0034: case 0x0037: case 0x0039: case 0x0040:
                break;
            default:
                UnknownCommands++;
                break;
            }
        }

        private void Text(string s, int words)
        {
            for(var i = 0; i < words; i++)
            {
                var a = 2 * i < s.Length ? s[2 * i] : 0;
                var b = 2 * i + 1 < s.Length ? s[2 * i + 1] : 0;
                readQueue.Enqueue((a << 8) | b);
            }
        }

        private void Argument(int w)
        {
            if(loading)
            {
                Pixels(w);
                return;
            }
            args.Add(w);
            var n = args.Count;
            switch(command)
            {
            case 0x0010:
                if(n == 1)
                {
                    readQueue.Clear();
                    readQueue.Enqueue(ReadRegister(w));
                }
                break;
            case 0x0011:
                if(n >= 2)
                {
                    var address = (args[0] + 2 * (n - 2)) & 0xFFFF;
                    registers[address] = w;
                }
                break;
            case 0x0020:
                if(n == 1)
                {
                    StartLoad(w, 0, 0, Width, Height);
                }
                break;
            case 0x0021:
                if(n == 5)
                {
                    StartLoad(args[0], args[1] & 0x7FF, args[2] & 0x7FF, args[3] & 0xFFF, args[4] & 0xFFF);
                }
                break;
            case 0x0034:
                if(n == 5)
                {
                    Display(args[0], args[1], args[2], args[3], args[4]);
                }
                break;
            case 0x0037:
                if(n == 7)
                {
                    Display(args[0], args[1], args[2], args[3], args[4]);
                }
                break;
            case 0x0039:
                if(n == 1 && w == 0)
                {
                    readQueue.Clear();
                    readQueue.Enqueue(Vcom);
                }
                if(n == 2 && (args[0] == 1 || args[0] == 2))
                {
                    Vcom = w;
                }
                break;
            }
        }

        private int ReadRegister(int address)
        {
            if(address == 0x1224)
            {
                return updating ? 0x00FF : 0;
            }
            return Register(address);
        }

        private void StartLoad(int arg, int x, int y, int w, int h)
        {
            swap = ((arg >> 8) & 1) != 0;
            bpp = new[] { 2, 3, 4, 8 }[(arg >> 4) & 3];
            LastBitsPerPixel = bpp;
            if((arg & 3) != 0)
            {
                RotatedLoads++;
            }
            lx = x;
            ly = y;
            lw = Math.Max(1, w);
            lh = Math.Max(1, h);
            lindex = 0;
            loading = true;
        }

        private void Pixels(int w)
        {
            if(swap)
            {
                w = ((w & 0xFF) << 8) | (w >> 8);
            }
            // 3 bpp travels as 4-bit slots with the pixel in the upper three bits (figure 7-17)
            var slot = bpp == 3 ? 4 : bpp;
            for(var i = 0; i < 16 / slot; i++)
            {
                var v = (w >> (i * slot)) & ((1 << slot) - 1);
                if(bpp == 3)
                {
                    v >>= 1;
                }
                var grey = (byte)(v << (8 - bpp));
                if(lindex < lw * lh)
                {
                    var px = lx + lindex % lw;
                    var py = ly + lindex / lw;
                    if(px < Width && py < Height)
                    {
                        memory[py * Width + px] = grey;
                        LoadedPixels++;
                    }
                }
                lindex++;
            }
        }

        private void Display(int x, int y, int w, int h, int mode)
        {
            LastMode = mode;
            var seconds = mode == 0 ? 2.0 : (mode == 1 ? 0.26 : (mode == 7 ? 0.12 : 0.45));
            var area = new byte[w * h];
            for(var j = 0; j < h; j++)
            {
                for(var i = 0; i < w; i++)
                {
                    var px = x + i;
                    var py = y + j;
                    if(px >= Width || py >= Height)
                    {
                        continue;
                    }
                    var g = memory[py * Width + px];
                    byte level;
                    if(mode == 0)
                    {
                        level = 0;
                    }
                    else if(mode == 1 || mode == 7)
                    {
                        level = g < 0x80 ? (byte)15 : (byte)0;
                    }
                    else
                    {
                        level = (byte)(15 - (g >> 4));
                    }
                    area[j * w + i] = level;
                }
            }
            updating = true;
            var gen = generation;
            PartTime.After(machine, seconds, () =>
            {
                if(gen != generation)
                {
                    return;
                }
                for(var j = 0; j < h; j++)
                {
                    for(var i = 0; i < w; i++)
                    {
                        if(x + i < Width && y + j < Height)
                        {
                            glass[(y + j) * Width + x + i] = area[j * w + i];
                        }
                    }
                }
                Updates++;
                updating = false;
            });
        }

        protected override int Level(int x, int y) => glass[y * Width + x];

        private enum Packet { None, Command, Write, Read, Ignore }

        private readonly IMachine machine;
        private readonly int imageBufferAddress, defaultVcom;
        private readonly double bootTime;
        private readonly byte[] memory, glass;
        private readonly Dictionary<int, int> registers = new Dictionary<int, int>();
        private readonly List<int> args = new List<int>();
        private readonly Queue<int> readQueue = new Queue<int>();
        private Packet packet;
        private int high, current, wordCount, command, generation, bpp, lx, ly, lw, lh, lindex;
        private bool haveHigh, loading, swap, updating, inReset;
    }
}
