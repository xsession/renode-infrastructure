//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// SparkFun Qwiic Single Relay (an ATtiny84 firmware in front of a relay), I2C 0x18 (alternate 0x19, the jumper).
    /// The protocol is the one of SparkFun's driver (SparkFun_Qwiic_Relay Arduino library, MIT):
    /// <list type="bullet">
    /// <item>Write one byte: 0x00 = relay off, 0x01 = relay on.</item>
    /// <item>0x05 (status): the next read returns 1 (on) or 0 (off). 0x04 (firmware version): the next 2-byte read
    /// returns the major and minor (tenths) number - the version is a constructor argument (<c>versionMajor</c>,
    /// <c>versionMinor</c>; the board's actual firmware version is not published in the sources).</item>
    /// <item>0x03 followed by an address (0x07..0x78) changes the address, stored in EEPROM: recorded here
    /// (<see cref="NewAddress"/>) - Renode cannot move a peripheral on the bus, so it takes effect at the next run.</item>
    /// </list>
    /// <see cref="Closed"/>, <see cref="Switchings"/>, <see cref="Output"/> (GPIO with the contact state, for a load).
    /// </summary>
    public class QwiicRelay : II2CPeripheral
    {
        public QwiicRelay(IMachine machine, int versionMajor = 1, int versionMinor = 0)
        {
            this.versionMajor = versionMajor;
            this.versionMinor = versionMinor;
            Output = new GPIO();
            Reset();
        }

        public GPIO Output { get; }
        public bool Closed { get; private set; }
        public int Switchings { get; private set; }
        public int NewAddress { get; private set; } = -1;

        public void Reset()
        {
            Closed = false;
            Switchings = 0;
            pending = 0x05;
            Output.Unset();
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            switch(data[0])
            {
            case 0x00:
                Set(false);
                break;
            case 0x01:
                Set(true);
                break;
            case 0x03:
                if(data.Length > 1 && data[1] >= 0x07 && data[1] <= 0x78)
                {
                    NewAddress = data[1];
                }
                break;
            case 0x04:
            case 0x05:
                pending = data[0];
                readIndex = 0;
                break;
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                if(pending == 0x04)
                {
                    r[i] = (byte)(readIndex == 0 ? versionMajor : readIndex == 1 ? versionMinor : 0);
                }
                else
                {
                    r[i] = (byte)(Closed ? 1 : 0);
                }
                readIndex++;
            }
            return r;
        }

        public void FinishTransmission()
        {
            readIndex = 0;
        }

        private void Set(bool on)
        {
            if(on && !Closed)
            {
                Switchings++;
            }
            Closed = on;
            Output.Set(on);
        }

        private readonly int versionMajor, versionMinor;
        private byte pending;
        private int readIndex;
    }
}
