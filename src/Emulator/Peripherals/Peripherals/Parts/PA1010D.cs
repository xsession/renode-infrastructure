//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// CDtop CD-PA1010D GNSS patch-antenna module (MT3333; Adafruit Mini GPS PA1010D), UART 9600 8N1 and I2C at 0x10
    /// (CD-PA1010D data sheet V.03): see <see cref="MediatekGnss"/> for the NMEA output and the PMTK commands.
    /// I2C: a read returns the next bytes of the NMEA stream the module also sends on its UART; with nothing to send it
    /// returns 0x0A (LF) filler, which the Adafruit_GPS library skips when it is not preceded by CR. Bytes written over
    /// I2C are commands, as on the UART (each byte may come in its own transfer).
    /// Not given by the sources and chosen here: the size of the I2C output buffer (<see cref="I2cBufferSize"/> bytes, the
    /// oldest bytes are lost beyond it), the bytes reaching it at the UART rate.
    /// Register it on the I2C bus at 0x10; pass <c>uart</c> as well to use both interfaces.
    /// </summary>
    public class PA1010D : MediatekGnss, II2CPeripheral
    {
        public PA1010D(IMachine machine, IUART uart = null, uint baud = 9600) : base(machine, uart, baud)
        {
            CharReceived += b =>
            {
                i2cOut.Enqueue(b);
                while(i2cOut.Count > I2cBufferSize)
                {
                    i2cOut.Dequeue();
                }
            };
            Reset();
        }

        public override string Model => "PA1010D";

        public int I2cBufferSize { get; set; } = 2048;

        public int I2cPending => i2cOut.Count;

        public override void Reset()
        {
            i2cOut.Clear();
            base.Reset();
        }

        public void Write(byte[] data)
        {
            foreach(var b in data)
            {
                WriteChar(b);
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = i2cOut.Count > 0 ? i2cOut.Dequeue() : (byte)0x0A;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private readonly Queue<byte> i2cOut = new Queue<byte>();
    }
}
