//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Sensor;
using Antmicro.Renode.Peripherals.Video;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// OmniVision OV5640 5 MP camera, its SCCB register side (7-bit address 0x3C): 16-bit register addresses sent
    /// high byte first, 8-bit values; more bytes in one write go to the following registers, and the address written
    /// last stays selected for reads (address write, stop or repeated start, read). Chip ID 0x300A/0x300B = 0x56/0x40
    /// (read only); SYSTEM CTROL0 0x3008: bit 7 software reset (every register back to its reset value, the bit clears
    /// itself), bit 6 software power down; SCCB slave ID 0x3100 = 0x78. Output size X_OUTPUT_SIZE 0x3808/0x3809
    /// (12 bits) and Y_OUTPUT_SIZE 0x380A/0x380B (11 bits), FORMAT CONTROL 0x4300 (0x3x YUV422, 0x6x RGB565, 0x2x
    /// RGB888, 0x0x raw), ISP FORMAT MUX 0x501F (0 YUV, 1 RGB, 3..5 raw), TIMING TC 0x3820/0x3821 (flip, mirror;
    /// 0x3821 bit 5 JPEG), test pattern 0x503D (bit 7 on). Every other register keeps what is written, so the drivers'
    /// init tables (0x3103, 0x3630.., PLL 0x3034-0x3037, AEC/AWB ..) are accepted and read back. Register names and ID:
    /// the Linux ov5640 driver.
    /// With <c>dcmi</c> (an STM32H7 DCMI) the frame the DCMI delivers follows the output size and format: 2 bytes a
    /// pixel for YUV422 / RGB565, 3 for RGB888, 1 for raw; JPEG is not modelled (the DCMI keeps the last size), and
    /// the picture is the DCMI's own test pattern or image, not the sensor's.
    /// Not in the sources, so chosen here: registers other than the ones above are 0 after reset; the output size
    /// after reset is the full array 2592 x 1944 and 0x4300 is 0x30 (YUV422); a write to 0x3100 is kept but the
    /// sensor stays at the address it was registered at; in power down the registers still answer (the real chip
    /// keeps SCCB alive in software power down).
    /// </summary>
    public class OV5640 : II2CPeripheral, ISensor
    {
        public OV5640(STM32H7_DCMI dcmi = null)
        {
            this.dcmi = dcmi;
            Reset();
        }

        public void Reset()
        {
            regs.Clear();
            foreach(var kv in Defaults)
            {
                regs[kv.Key] = kv.Value;
            }
            pointer = 0;
            pending.Clear();
            SoftwareResets = 0;
        }

        public void FinishTransmission()
        {
            pending.Clear();
        }

        public void Write(byte[] data)
        {
            foreach(var b in data)
            {
                if(pending.Count < 2)
                {
                    pending.Add(b);
                    if(pending.Count == 2)
                    {
                        pointer = (ushort)((pending[0] << 8) | pending[1]);
                    }
                    continue;
                }
                WriteRegister(pointer, b);
                pointer++;
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = Register((ushort)(pointer + i));
            }
            return r;
        }

        public byte Register(ushort address) => regs.TryGetValue(address, out var v) ? v : (byte)0;

        public int SoftwareResets { get; private set; }

        public bool PoweredDown => (Register(0x3008) & 0x40) != 0;

        public int OutputWidth => ((Register(0x3808) & 0x0F) << 8) | Register(0x3809);

        public int OutputHeight => ((Register(0x380A) & 0x07) << 8) | Register(0x380B);

        public bool Jpeg => (Register(0x3821) & 0x20) != 0;

        public bool TestPattern => (Register(0x503D) & 0x80) != 0;

        /// <summary>The output format as the format registers set it: YUV422, RGB565, RGB888, RAW or JPEG.</summary>
        public string Format
        {
            get
            {
                if(Jpeg)
                {
                    return "JPEG";
                }
                var mux = Register(0x501F) & 0x07;
                if(mux >= 3)
                {
                    return "RAW";
                }
                switch(Register(0x4300) >> 4)
                {
                case 0x6: return "RGB565";
                case 0x2: return "RGB888";
                case 0x0: return mux == 1 ? "RGB" : "RAW";
                case 0x3: return "YUV422";
                default: return "0x" + Register(0x4300).ToString("X2");
                }
            }
        }

        public int BytesPerPixel
        {
            get
            {
                switch(Format)
                {
                case "RGB888": return 3;
                case "RAW": return 1;
                default: return 2;
                }
            }
        }

        private void WriteRegister(ushort address, byte value)
        {
            if(address == 0x300A || address == 0x300B)
            {
                return;
            }
            if(address == 0x3008 && (value & 0x80) != 0)
            {
                this.Log(LogLevel.Debug, "OV5640: software reset");
                var resets = SoftwareResets + 1;
                Reset();
                SoftwareResets = resets;
                regs[0x3008] = (byte)(value & 0x7F);
                UpdateDcmi();
                return;
            }
            if(address == 0x3100 && value != 0x78)
            {
                this.Log(LogLevel.Warning, "OV5640: SCCB slave ID set to 0x{0:X2}; the model stays at its registered address", value);
            }
            regs[address] = value;
            if((address >= 0x3808 && address <= 0x380B) || address == 0x4300 || address == 0x501F || address == 0x3821)
            {
                UpdateDcmi();
            }
        }

        private void UpdateDcmi()
        {
            if(dcmi == null || Jpeg || OutputWidth == 0 || OutputHeight == 0)
            {
                return;
            }
            dcmi.FrameWidth = OutputWidth;
            dcmi.FrameHeight = OutputHeight;
            dcmi.BytesPerPixel = BytesPerPixel;
        }

        private static readonly Dictionary<ushort, byte> Defaults = new Dictionary<ushort, byte>
        {
            { 0x300A, 0x56 }, { 0x300B, 0x40 },
            { 0x3008, 0x02 },
            { 0x3100, 0x78 },
            { 0x3808, 0x0A }, { 0x3809, 0x20 },     // 2592
            { 0x380A, 0x07 }, { 0x380B, 0x98 },     // 1944
            { 0x4300, 0x30 },
        };

        private readonly STM32H7_DCMI dcmi;
        private readonly Dictionary<ushort, byte> regs = new Dictionary<ushort, byte>();
        private readonly List<byte> pending = new List<byte>();
        private ushort pointer;
    }
}
