//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Honeywell MPR pressure sensor (MPRLS0025PA: 0 to 25 psi absolute), I2C 0x18. It has no identity.
    /// <list type="bullet">
    /// <item>AA 00 00 measures for 5 ms. Every read starts with the status byte: 0x40 powered, 0x20 busy; then 24 bits, high
    /// byte first, 10 % to 90 % of the full scale over the range of pressure.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is EOC, high when a measurement is done.</item>
    /// </list>
    /// Parts with other ranges or transfer functions, and the RST pin, are not modelled.
    /// </summary>
    [Chip("MPRLS", 0x18)]
    public class MPRLS : SensorChip
    {
        public MPRLS(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("hPa", 0, 1723)] public double Pressure { get; set; } = 1013.25;

        public override void Write(byte[] data)
        {
            foreach(var value in data)
            {
                if(written < 3)
                {
                    command = command << 8 | value;
                }
                written++;
            }
        }

        public override byte[] Read(int count = 1)
        {
            if(written > 0)
            {
                FinishTransmission();
            }
            Update();
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                answer[i] = position == 0 ? (byte)(Converting ? 0x60 : 0x40) : position < 4 ? (byte)(output >> 8 * (3 - position)) : (byte)0;
                position++;
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            if(written == 3 && command == 0xAA0000)
            {
                Update();
                Interrupt.Set(false);
                Single(0.005);
            }
            written = command = position = 0;
        }

        protected override void PowerOn()
        {
            written = command = position = output = 0;
            Interrupt.Set(false);
        }

        protected override bool InterruptUsed => true;

        protected override void Sample()
        {
            var part = Pressure / HectopascalPerPsi / 25;
            output = Unsigned((0.1 + 0.8 * part) * 16777216, 24);
            Interrupt.Set(true);
        }

        private int written, command, position, output;

        private const double HectopascalPerPsi = 68.947572932;
    }
}
