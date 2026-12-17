//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Maxim MAX6675 converter for a type K thermocouple with cold-junction compensation, SPI read only (mode 0, 16 bits, MSB
    /// first): D15 a dummy sign bit, always 0; D14-D3 the temperature in 0.25 °C (12 bits, 0 to +1023.75 °C); D2 high while the
    /// thermocouple is open; D1 low, the device ID; D0 three-state (read here as 0).
    /// <para>Pulling CS low stops the conversion that runs and the last finished result is shifted out; CS high starts a new
    /// one, done after the typical 0.17 s (0.22 s at most). The first one starts at power-on.</para>
    /// <para>Two ways to wire it: on an SPI controller (<c>@ spi N</c>), or on pins for a bit-banging firmware: GPIO input 0 is
    /// CS, 1 is SCK, and <see cref="SO"/> is the data line. The first bit comes when CS falls, each next one on the falling
    /// edge of SCK after the master's rising edge took the one before (an SCK left high by the last read shifts nothing).</para>
    /// Not stated in the data sheet, and so chosen here: the result before the first conversion is done (0), what D14-D3 hold
    /// while the thermocouple is open (the temperature that is set) and the level of the three-state D0 (0). Temperatures below
    /// 0 °C read 0, those above 1023.75 °C read 1023.75; the chip's own error (up to 8 LSB) is not modelled.
    /// </summary>
    [Chip("MAX6675", 0)]
    public class MAX6675 : SensorChip
    {
        public MAX6675(IMachine machine) : base(machine)
        {
            SO = new GPIO();
            Reset();
        }

        [Measures("degC", 0, 1023.75)] public double Temperature { get; set; } = 25;

        /// <summary>The thermocouple is broken or not connected (D2).</summary>
        public bool OpenCircuit { get; set; }

        /// <summary>The serial data output, when the chip is wired on pins.</summary>
        public GPIO SO { get; }

        /// <summary>The 16 bits of the last finished conversion.</summary>
        public int Result => result;

        public override void Write(byte[] data)
        {
        }

        public override byte[] Read(int count = 1) => new byte[count];

        public override byte Transmit(byte data)
        {
            if(position == 0)
            {
                Select();
            }
            return position < 2 ? (byte)(shift >> 8 - 8 * position++) : (byte)0;
        }

        public override void FinishTransmission()
        {
            position = 0;
            Deselect();
        }

        public override void OnGPIO(int number, bool value)
        {
            switch(number)
            {
            case 0:                                                             // CS, active low
                if(selected != value)
                {
                    return;                                                     // no edge
                }
                if(!value)
                {
                    Select();
                    rises = 0;
                    SO.Set((shift >> 15 & 1) != 0);
                }
                else
                {
                    Deselect();
                    SO.Set(true);                                               // three-state: the module's pull-up
                }
                break;
            case 1:                                                             // SCK
                if(selected && !sck && value)
                {
                    rises++;                                                    // the master took a bit
                }
                else if(selected && sck && !value && rises > 0 && rises < 16)
                {
                    SO.Set((shift >> 15 - rises & 1) != 0);                     // the next one; a fall before any rise
                }                                                               // (SCK idle high) shifts nothing
                sck = value;
                break;
            }
        }

        protected override void PowerOn()
        {
            result = 0;
            shift = 0;
            position = 0;
            selected = false;
            sck = false;
            SO.Set(true);
            Single(ConversionTime);
        }

        protected override void Sample()
        {
            result = Unsigned(Temperature * 4, 12) << 3 | (OpenCircuit ? 0x04 : 0);
        }

        private void Select()
        {
            Update();                                                           // a conversion that is done counts
            StopSampling();                                                     // CS low stops the one that runs
            selected = true;
            shift = result;
        }

        private void Deselect()
        {
            selected = false;
            Single(ConversionTime);
        }

        private int result;
        private int shift;
        private int position;
        private int rises;
        private bool selected;
        private bool sck;

        private const double ConversionTime = 0.17;                             // typical; 0.22 s at most
    }
}
