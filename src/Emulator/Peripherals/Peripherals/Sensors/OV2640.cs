//
// Copyright (c) 2010-2026 Antmicro
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;

using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Sensor;
using Antmicro.Renode.Peripherals.Video;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// OmniVision OV2640 2 MP camera, its SCCB register side (7-bit address 0x30). Two banks of 256 byte registers
    /// selected by 0xFF (0 = DSP, 1 = sensor). Sensor bank: PID 0x0A = 0x26 and VER 0x0B = 0x42 (product 0x2642),
    /// MIDH/MIDL 0x1C/0x1D = 0x7F/0xA2 (read only), COM7 0x12 (bit 7 SRST resets every register, bits 6:4 the
    /// resolution UXGA/SVGA/CIF, bit 1 colour bar). DSP bank: IMAGE_MODE 0xDA (bit 4 JPEG, bits 3:2 YUV422/RAW10/
    /// RGB565, bit 0 byte swap), ZMOW/ZMOH/ZMHH 0x5A/0x5B/0x5C (output width and height / 4), RESET 0xE0. Every other
    /// register keeps what is written, so init tables read back. Register addresses, ID values and bit fields: the
    /// Linux ov2640 driver. A register address written once stays selected: an SCCB read (address write, stop, read)
    /// returns it; more bytes in one write go to the following registers.
    /// Used by <see cref="ArduCAMMini2MPPlus"/> (pass the parent for its log) or on its own on an I2C bus; with
    /// <c>dcmi</c> (an STM32H7 DCMI) the frame size and bytes per pixel the DCMI delivers follow the output size and
    /// format registers (RGB565/YUV422: 2 bytes a pixel, RAW10 on the 8-bit bus: 1; JPEG is not modelled: the DCMI
    /// keeps the last size). Not in the sources, so chosen here: every register is 0 after reset (the real chip has
    /// other power-up values in some of them), the output size is 0 x 0 until ZMOW/ZMOH are written.
    /// </summary>
    public class OV2640 : II2CPeripheral, ISensor
    {
        public OV2640(IPeripheral parent = null, STM32H7_DCMI dcmi = null)
        {
            this.parent = parent;
            this.dcmi = dcmi;
            Reset();
        }

        public void FinishTransmission()
        {
            addressPhase = true;
        }

        public void Write(byte[] data)
        {
            foreach(var b in data)
            {
                if(addressPhase)
                {
                    address = b;
                    addressPhase = false;
                    continue;
                }
                WriteRegister(address, b);
                address++;
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = ReadRegister((byte)(address + i));
            }
            return r;
        }

        public void Reset()
        {
            Array.Clear(dsp, 0, dsp.Length);
            Array.Clear(sensor, 0, sensor.Length);
            bankSensor = false;
            address = 0;
            addressPhase = true;
            Resets++;
        }

        /// <summary>DSP bank register (bank 0).</summary>
        public byte DspRegister(byte reg) => reg == BankSelect ? (byte)(bankSensor ? 1 : 0) : dsp[reg];

        /// <summary>Sensor bank register (bank 1).</summary>
        public byte SensorRegister(byte reg) => ReadSensor(reg);

        public int Resets { get; private set; }

        public OutputFormat Format => (OutputFormat)((dsp[ImageMode] >> 2) & 3);

        public bool Jpeg => (dsp[ImageMode] & 0x10) != 0;

        public bool ColorBar => (sensor[Com7] & 0x02) != 0;

        public uint OutputWidth => (uint)(dsp[Zmow] | ((dsp[Zmhh] & 0x03) << 8)) * 4;

        public uint OutputHeight => (uint)(dsp[Zmoh] | (((dsp[Zmhh] >> 2) & 0x01) << 8)) * 4;

        public int BytesPerPixel => Format == OutputFormat.RAW10_DVP ? 1 : 2;

        private byte ReadRegister(byte reg)
        {
            if(reg == BankSelect)
            {
                return (byte)(bankSensor ? 1 : 0);
            }
            return bankSensor ? ReadSensor(reg) : dsp[reg];
        }

        private byte ReadSensor(byte reg)
        {
            switch(reg)
            {
            case Pid: return 0x26;
            case Ver: return 0x42;
            case Midh: return 0x7F;
            case Midl: return 0xA2;
            case BankSelect: return (byte)(bankSensor ? 1 : 0);
            default: return sensor[reg];
            }
        }

        private void WriteRegister(byte reg, byte value)
        {
            if(reg == BankSelect)
            {
                bankSensor = (value & 1) != 0;
                return;
            }
            if(bankSensor)
            {
                if(reg == Com7 && (value & 0x80) != 0)
                {
                    Log(LogLevel.Debug, "OV2640: system reset (COM7 SRST)");
                    Reset();
                    bankSensor = true;
                    UpdateDcmi();
                    return;
                }
                if(reg == Pid || reg == Ver || reg == Midh || reg == Midl)
                {
                    return;
                }
                sensor[reg] = value;
            }
            else
            {
                dsp[reg] = value;
                if(reg == ImageMode || reg == Zmow || reg == Zmoh || reg == Zmhh)
                {
                    UpdateDcmi();
                }
            }
        }

        private void UpdateDcmi()
        {
            if(dcmi == null || OutputWidth == 0 || OutputHeight == 0 || Jpeg)
            {
                return;
            }
            dcmi.FrameWidth = (int)OutputWidth;
            dcmi.FrameHeight = (int)OutputHeight;
            dcmi.BytesPerPixel = BytesPerPixel;
            Log(LogLevel.Debug, "OV2640: output {0} x {1} {2}", OutputWidth, OutputHeight, Format);
        }

        private void Log(LogLevel level, string message, params object[] args)
        {
            (parent ?? (IPeripheral)this).Log(level, message, args);
        }

        private const byte BankSelect = 0xFF;
        // sensor bank
        private const byte Pid = 0x0A;
        private const byte Ver = 0x0B;
        private const byte Com7 = 0x12;
        private const byte Midh = 0x1C;
        private const byte Midl = 0x1D;
        // DSP bank
        private const byte Zmow = 0x5A;
        private const byte Zmoh = 0x5B;
        private const byte Zmhh = 0x5C;
        private const byte ImageMode = 0xDA;

        private readonly IPeripheral parent;
        private readonly STM32H7_DCMI dcmi;
        private readonly byte[] dsp = new byte[256];
        private readonly byte[] sensor = new byte[256];
        private bool bankSensor;
        private byte address;
        private bool addressPhase;

        public enum OutputFormat
        {
            YUV422 = 0,
            RAW10_DVP = 1,
            RGB565 = 2,
            Reserved = 3
        }
    }
}
