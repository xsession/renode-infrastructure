//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// An I2C bus on two GPIO lines, for firmware that bit-bangs I2C: it decodes the levels a master drives and
    /// serves the I2C devices registered on it by address (<c>@ bus 0x50</c>).
    /// <list type="bullet">
    /// <item>GPIO inputs: 0 = SCL, 1 = SDA (the pin levels). Output 0 is the bus's pull on SDA: low while a device
    /// acknowledges or sends a 0, high (released) otherwise. Wire it to the SDA pin's input, so the pin reads low
    /// when the master releases it and a device pulls.</item>
    /// <item>START / STOP (SDA falling / rising while SCL is high), bits on SCL rising, MSB first; the address byte
    /// selects a device (acknowledged when one is registered), written bytes go to it at the STOP or a repeated START,
    /// read bytes come from it one at a time until the master does not acknowledge.</item>
    /// </list>
    /// </summary>
    public class BitBangI2CBus : SimpleContainer<II2CPeripheral>, IGPIOReceiver, INumberedGPIOOutput
    {
        public BitBangI2CBus(IMachine machine) : base(machine)
        {
            Connections = new Dictionary<int, IGPIO> { { 0, new GPIO() } };
            Reset();
        }

        public override void Reset()
        {
            scl = true;
            sda = true;
            state = State.Idle;
            writeBuffer.Clear();
            device = null;
            Pull(false);
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                var rising = value && !scl;
                var falling = !value && scl;
                scl = value;
                if(rising)
                {
                    ClockRising();
                }
                else if(falling)
                {
                    ClockFalling();
                }
            }
            else if(number == 1)
            {
                var previous = sda;
                sda = value;
                if(scl && previous && !value)
                {
                    Start();
                }
                else if(scl && !previous && value)
                {
                    Stop();
                }
            }
        }

        private void Start()
        {
            Flush();
            state = State.Address;
            bits = 0;
            shift = 0;
        }

        private void Stop()
        {
            Flush();
            device?.FinishTransmission();
            device = null;
            state = State.Idle;
            Pull(false);
        }

        private void Flush()
        {
            if(device != null && writeBuffer.Count > 0)
            {
                device.Write(writeBuffer.ToArray());
            }
            writeBuffer.Clear();
        }

        private void ClockRising()
        {
            switch(state)
            {
            case State.Address:
            case State.Write:
                shift = (shift << 1) | (sda ? 1 : 0);
                bits++;
                break;
            case State.ReadAcknowledge:
                // the master acknowledges (low) to get another byte
                masterAcknowledged = !sda;
                break;
            }
        }

        private void ClockFalling()
        {
            switch(state)
            {
            case State.Address:
                if(bits == 8)
                {
                    var address = shift >> 1;
                    reading = (shift & 1) != 0;
                    device = TryGetByAddress(address, out var found) ? found : null;
                    if(device == null)
                    {
                        this.Log(LogLevel.Debug, "No device at 0x{0:X}", address);
                        state = State.Idle;
                        Pull(false);
                        return;
                    }
                    Pull(true);
                    state = State.AddressAcknowledge;
                }
                break;
            case State.AddressAcknowledge:
                Pull(false);
                if(reading)
                {
                    LoadReadByte();
                }
                else
                {
                    state = State.Write;
                    bits = 0;
                    shift = 0;
                }
                break;
            case State.Write:
                if(bits == 8)
                {
                    writeBuffer.Add((byte)shift);
                    Pull(true);
                    state = State.WriteAcknowledge;
                }
                break;
            case State.WriteAcknowledge:
                Pull(false);
                state = State.Write;
                bits = 0;
                shift = 0;
                break;
            case State.Read:
                if(++bits == 8)
                {
                    Pull(false);
                    state = State.ReadAcknowledge;
                }
                else
                {
                    Pull(((readByte << bits) & 0x80) == 0);
                }
                break;
            case State.ReadAcknowledge:
                if(masterAcknowledged)
                {
                    LoadReadByte();
                }
                else
                {
                    state = State.Idle;
                    Pull(false);
                }
                break;
            }
        }

        private void LoadReadByte()
        {
            var data = device.Read(1);
            readByte = data.Length > 0 ? data[0] : 0xFF;
            state = State.Read;
            bits = 0;
            Pull((readByte & 0x80) == 0);
        }

        /// <summary>Pull SDA low (true) or release it.</summary>
        private void Pull(bool low)
        {
            Connections[0].Set(!low);
        }

        private bool scl;
        private bool sda;
        private bool reading;
        private bool masterAcknowledged;
        private int bits;
        private int shift;
        private int readByte;
        private State state;
        private II2CPeripheral device;
        private readonly List<byte> writeBuffer = new List<byte>();

        private enum State
        {
            Idle,
            Address,
            AddressAcknowledge,
            Write,
            WriteAcknowledge,
            Read,
            ReadAcknowledge,
        }
    }
}
