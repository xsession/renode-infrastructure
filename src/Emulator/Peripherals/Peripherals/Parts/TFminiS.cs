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
    /// Benewake TFmini-S lidar (0.1-12 m), from the SJ-PM-TFmini-S A01 product manual. UART mode (the default):
    /// 115200 8N1, the 9-byte frames and commands of <see cref="BenewakeLidar"/>; the commands it answers (table 12):
    /// 01 version (5A 07 01 V1 V2 V3 SU, V3 the major), 02 system reset (status 0), 03 frame rate (1-1000 Hz,
    /// 0 = trigger mode), 04 trigger detection (answered with a data frame), 05 output format (1 cm, 2 Pixhawk,
    /// 6 mm), 06 baud rate, 07 output on/off, 0A interface (0 UART, 1 I2C: no answer; it takes effect after save
    /// and a reset), 0B I2C address, 10 restore factory settings, 11 save (status 0), 22 strength threshold (x10)
    /// and the distance under it, 35 low power mode. Abnormal distances (table 8): strength below the threshold
    /// gives the threshold's distance (factory: -1 = 65535), strength saturation (<see cref="Amplitude"/> 65535)
    /// gives -2, ambient light saturation (<see cref="AmbientSaturated"/>) gives -4. Distance range 0..1200 cm.
    /// I2C mode (<c>i2c: true</c>, or 0A 01 + save + reset; register the part on the I2C bus at 0x10): the master
    /// writes the same command frames and reads the answers; 5A 05 00 01 60 (cm) or 5A 05 00 06 65 (mm) loads a
    /// 9-byte data frame to read.
    /// Not in the manual, chosen here: the firmware version 3.2.1 (the version named in table 12's remark) and the
    /// limit of the reported distance to 0..1200 cm (the 12 m range); the I/O output mode (3B) is not modelled.
    /// </summary>
    public class TFminiS : BenewakeLidar
    {
        public TFminiS(IMachine machine, IUART uart = null, bool i2c = false, uint baud = 115200) : base(machine, uart, i2c, baud)
        {
            Reset();
        }

        public bool AmbientSaturated { get; set; }

        protected override Settings Factory()
        {
            return new Settings { Baud = (int)defaultBaud, MaxDist = 1200, AmpThreshold = 10, DummyDist = 0xFFFF };
        }

        protected override byte[] Version => new byte[] { 1, 2, 3 };

        protected override int? AbnormalDistance()
        {
            if(AmbientSaturated)
            {
                return 0xFFFC;
            }
            if(Amplitude >= 0xFFFF)
            {
                return 0xFFFE;
            }
            return null;
        }

        protected override byte[] Command(byte id, byte[] p, out bool handled)
        {
            switch(id)
            {
            case 0x00:
                // obtain data frame (I2C mode)
                handled = true;
                if(I2CMode)
                {
                    ExtraFrame = true;
                    pendingMm = p.Length >= 1 && p[0] == 6;
                }
                return null;
            case 0x0A:
                handled = true;
                if(p.Length >= 1)
                {
                    current.I2C = p[0] == 1;
                }
                return null;
            default:
                return base.Command(id, p, out handled);
            }
        }
    }
}
