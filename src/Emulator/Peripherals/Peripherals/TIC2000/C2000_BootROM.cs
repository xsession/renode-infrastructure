//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.IO;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Memory;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.TIC2000
{
    /// <summary>
    /// Writes generated contents into the MappedMemory standing in for TI's boot ROM or the
    /// TI-reserved OTP (their real contents are not distributed); the CPU executes from it like
    /// from the real ROM. Not on the bus (place it "@ none" and give it the memory).
    ///
    /// kind "bootrom" (0x3F8000, 32K words): the reset vector at 0x3FFFC0 points to an InitBoot
    /// stub at 0x3FF400 that sets OBJMODE, AMODE = 0, M0M1MAP, DP = 0, OVM = 0, PM = 0, SP = 0x0002
    /// (the boot ROM stack in M0) and branches to the entry of <see cref="BootMode"/>: "flash"
    /// (0x3F7FF6, the default), "ram" (M0 0x000000), "otp" (0x3D7800) or "wait" (loops). The other
    /// vectors lead to ESTOP0 followed by a branch to itself. Everything else reads 0: the IQmath
    /// and FPU tables, the peripheral boot loaders (SCI, SPI, I2C, eCAN, parallel) and the
    /// CSM dummy reads are not present; <see cref="LoadImage"/> loads a ROM dump instead.
    ///
    /// kind "tiotp" (0x3D7C00, 1K words; the memory should be erased, ResetByte 0xFF): Device_cal
    /// at 0x3D7C80 only returns (LRETR) - the trims it would write are not used by the models;
    /// getTempSlope (0x3D7E82) and getTempOffset (0x3D7E85) return typical factory values.
    /// The image is written again at every reset (unless a dump was loaded).
    /// </summary>
    public class C2000_BootROM : IPeripheral
    {
        public C2000_BootROM(IMachine machine, MappedMemory memory, string kind = "bootrom", string bootMode = "flash")
        {
            this.memory = memory;
            this.kind = kind;
            image = new ushort[memory.Size / 2];
            this.bootMode = bootMode;
            Generate();
        }

        public string BootMode
        {
            get => bootMode;
            set
            {
                bootMode = value;
                Generate();
            }
        }

        /// <summary>Replace the contents with a raw dump (little-endian 16-bit words from the region start).</summary>
        public void LoadImage(ReadFilePath path)
        {
            var bytes = File.ReadAllBytes(path);
            if(bytes.Length > 2 * image.Length)
            {
                throw new RecoverableException(string.Format("image is {0} bytes, the region holds {1}", bytes.Length, 2 * image.Length));
            }
            for(var i = 0; i + 1 < bytes.Length; i += 2)
            {
                image[i / 2] = (ushort)(bytes[i] | (bytes[i + 1] << 8));
            }
            loaded = true;
            for(var i = 0; i < image.Length; i++)
            {
                memory.WriteWord(2L * i, image[i]);
            }
        }

        public void Reset()
        {
            if(!loaded)
            {
                Generate();
            }
        }

        private const ushort TempSlope = 5196;
        private const ushort TempOffset = 1750;

        private void Generate()
        {
            if(loaded)
            {
                return;
            }
            Array.Clear(image, 0, image.Length);
            if(kind == "tiotp")
            {
                Put(0x80, 0x0006);                              // Device_cal: LRETR
                // getTempSlope (0x3D7E82) and getTempOffset (0x3D7E85): MOV ACC,#k; LRETR.
                // Typical F2806x factory values (Q15 degC per ADC code, ADC code at 0 degC).
                Put(0x282, 0xFF20); Put(0x283, TempSlope); Put(0x284, 0x0006);
                Put(0x285, 0xFF20); Put(0x286, TempOffset); Put(0x287, 0x0006);
                return;
            }
            if(kind != "bootrom")
            {
                throw new ConstructionException("kind must be \"bootrom\" or \"tiotp\"");
            }
            uint entry;
            switch(bootMode)
            {
            case "flash": entry = 0x3F7FF6; break;
            case "ram": entry = 0x000000; break;
            case "otp": entry = 0x3D7800; break;
            case "wait": entry = trap + 1; break;
            default: throw new RecoverableException("boot mode must be flash, ram, otp or wait");
            }
            var p = (int)(initBoot - baseWord);
            ushort[] code =
            {
                0x561F,                 // SETC OBJMODE
                0x5616,                 // CLRC AMODE
                0x2940,                 // CLRC PAGE0
                0x561A,                 // SETC M0M1MAP
                0x761F, 0x0000,         // MOVW DP, #0
                0x2902,                 // CLRC OVM
                0xFF69,                 // SPM 0
                0x28AD, 0x0002,         // MOV SP, #0x0002
                (ushort)(0x0040 | (entry >> 16)), (ushort)entry,   // LB entry
            };
            foreach(var w in code)
            {
                Put(p++, w);
            }
            Put((int)(trap - baseWord), 0x7625);                // ESTOP0
            Put((int)(trap - baseWord) + 1, 0x6FFF);            // SB $, UNC
            var vectors = (int)(0x3FFFC0 - baseWord);
            for(var v = 0; v < 32; v++)
            {
                var target = v == 0 ? initBoot : trap;
                Put(vectors + 2 * v, (ushort)target);
                Put(vectors + 2 * v + 1, (ushort)(target >> 16));
            }
        }

        private void Put(int offset, ushort value)
        {
            if(offset >= 0 && offset < image.Length)
            {
                image[offset] = value;
                memory.WriteWord(2L * offset, value);
            }
        }

        private readonly MappedMemory memory;
        private readonly string kind;
        private string bootMode;
        private bool loaded;
        private readonly ushort[] image;

        private const uint baseWord = 0x3F8000;
        private const uint initBoot = 0x3FF400;
        private const uint trap = 0x3FF420;
    }
}
