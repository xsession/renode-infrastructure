//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The "9555" family of I2C I/O expanders with input / output / polarity inversion / configuration registers:
    /// 16-bit PCA9555, TCA9555, XL9555 (100 kOhm pull-ups on the I/Os), PCA9535, TCA9535, XL9535 (no pull-ups), and the
    /// 8-bit PCA9554/TCA9554 (pull-ups, 0x20-0x27), PCA9554A/TCA9554A (pull-ups, 0x38-0x3F) and PCA9534/TCA9534 (none).
    /// The address is the registration. From TI SCPS200E (TCA9555), TI SCPS233E (TCA9554) and XINLUDA's XL9535/XL9555
    /// data sheet rev 2.3 (whose register map, command byte and interrupt rule are the same as the TCA9555/TCA9535 ones -
    /// XL9535 = '9535, XL9555 = '9555 with pull-ups):
    /// <list type="bullet">
    /// <item>16-bit: command byte 0-7 = Input 0/1 (read only), Output 0/1 (POR 0xFF), Polarity Inversion 0/1 (POR 0),
    /// Configuration 0/1 (POR 0xFF: 1 = input). After each data byte (read or write) the pointer moves to the other
    /// register of the pair (Input 1 is followed by Input 0). The pointer stays until a new command byte.</item>
    /// <item>8-bit: command byte 0-3 (Input, Output, Polarity, Configuration); the pointer does not increment: several
    /// bytes written go to the same register, the last one stays.</item>
    /// <item>Input registers read the pin levels whether the pin is an input or an output; polarity inversion applies to
    /// input pins only. Output register bits have no effect on input pins.</item>
    /// <item>INT (open drain, active low): active while an input pin of a port differs from the value it had when that
    /// port's Input register was last read (or at power-on); reading that port's Input register, or the pin returning,
    /// clears it; a port's read does not clear the other port's change; output pins never interrupt. (TI: "resetting
    /// ... when data on the port is changed to the original setting or data is read from the port that generated the
    /// interrupt".)</item>
    /// </list>
    /// Pins: <see cref="ExpanderPins"/> GPIOs 0-15 (0-7 for 8-bit; port 1 pins are 8-15), output N is INT (also
    /// <see cref="INT"/>, high when not active = the board's pull-up). Not modelled: the I2C bus timing, the TI note that
    /// changing an output to an input may raise a false interrupt is reproduced only by the rule above.
    /// </summary>
    public class PCA9555 : ExpanderPins, II2CPeripheral
    {
        public PCA9555(IMachine machine, string chip = "PCA9555") : base(machine, Width(chip), 1)
        {
            Chip = chip.ToUpperInvariant();
            Ports = PinCount / 8;
            PullUps = !Chip.Contains("9535") && !Chip.Contains("9534");
            Reset();
        }

        public string Chip { get; }

        public int Ports { get; }

        /// <summary>True for the parts with the internal 100 kOhm I/O pull-ups.</summary>
        public bool PullUps { get; }

        public GPIO INT => Extra(0);

        public bool InterruptActive { get; private set; }

        /// <summary>How many times INT became active.</summary>
        public int Interrupts { get; private set; }

        /// <summary>Register by command byte (0-7, or 0-3 for the 8-bit parts) as the chip would read it.</summary>
        public int RegisterValue(int command)
        {
            return Get(command);
        }

        public override void Reset()
        {
            for(var p = 0; p < 2; p++)
            {
                output[p] = 0xFF;
                polarity[p] = 0;
                config[p] = 0xFF;
            }
            pointer = 0;
            Interrupts = 0;
            ResetPins();
            for(var p = 0; p < Ports; p++)
            {
                snapshot[p] = PortPins(p);
            }
            UpdateInterrupt();
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0] & (Ports == 2 ? 7 : 3);
            for(var i = 1; i < data.Length; i++)
            {
                Set(pointer, data[i]);
                pointer = Next(pointer);
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = (byte)Get(pointer);
                if(pointer < Ports)
                {
                    snapshot[pointer] = PortPins(pointer);   // reading the Input register resets that port's interrupt
                }
                pointer = Next(pointer);
            }
            UpdateInterrupt();
            return r;
        }

        public void FinishTransmission()
        {
        }

        protected override int Drive(int pin)
        {
            var p = pin >> 3;
            var bit = 1 << (pin & 7);
            if((config[p] & bit) != 0)
            {
                return 0;
            }
            return (output[p] & bit) != 0 ? 1 : -1;
        }

        protected override int Pull(int pin) => PullUps ? 1 : 0;

        protected override void OnPinsChanged(int changed)
        {
            UpdateInterrupt();
        }

        private int Next(int p)
        {
            return Ports == 2 ? p ^ 1 : p;
        }

        private int PortPins(int port) => (Levels >> (8 * port)) & 0xFF;

        private int Get(int command)
        {
            var reg = Ports == 2 ? command >> 1 : command;
            var port = Ports == 2 ? command & 1 : 0;
            switch(reg)
            {
            case 0: return PortPins(port) ^ (polarity[port] & config[port]);
            case 1: return output[port];
            case 2: return polarity[port];
            case 3: return config[port];
            default: return 0;
            }
        }

        private void Set(int command, byte value)
        {
            var reg = Ports == 2 ? command >> 1 : command;
            var port = Ports == 2 ? command & 1 : 0;
            switch(reg)
            {
            case 0: return;     // input registers: writes have no effect
            case 1: output[port] = value; break;
            case 2: polarity[port] = value; break;
            case 3: config[port] = value; break;
            }
            UpdatePins();
        }

        private void UpdateInterrupt()
        {
            var active = false;
            for(var p = 0; p < Ports; p++)
            {
                if(((PortPins(p) ^ snapshot[p]) & config[p]) != 0)
                {
                    active = true;
                }
            }
            if(active && !InterruptActive)
            {
                Interrupts++;
            }
            InterruptActive = active;
            INT.Set(!active);
        }

        private static int Width(string chip)
        {
            var c = chip.ToUpperInvariant();
            switch(c)
            {
            case "PCA9555": case "TCA9555": case "XL9555": case "PCA9535": case "TCA9535": case "XL9535":
                return 16;
            case "PCA9554": case "TCA9554": case "PCA9554A": case "TCA9554A": case "PCA9534": case "TCA9534":
                return 8;
            default:
                throw new Exceptions.ConstructionException(
                    $"unknown chip {chip}: PCA9555, TCA9555, XL9555, PCA9535, TCA9535, XL9535, PCA9554(A), TCA9554(A), PCA9534, TCA9534");
            }
        }

        private readonly byte[] output = new byte[2], polarity = new byte[2], config = new byte[2];
        private readonly int[] snapshot = new int[2];
        private int pointer;
    }
}
