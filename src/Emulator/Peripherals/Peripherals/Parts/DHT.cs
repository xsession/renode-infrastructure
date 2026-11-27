//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// DHT11 / DHT22 (AM2302) / DHT21 humidity and temperature sensor on its single-wire data line.
    /// Connect the MCU pin's open-drain view to input 0 (on an AVR port: output 8+n, low while the MCU drives
    /// the pin low) and <see cref="Data"/> to the pin's input. After the host holds the line low for the start
    /// signal (at least 0.5 ms; the Adafruit library uses 20 ms for the DHT11, 1.1 ms for the DHT22) and
    /// releases it, the sensor answers 30 µs later: 80 µs low, 80 µs high, then 40 bits (50 µs low, then
    /// 26 µs high for 0 or 70 µs for 1) MSB first, and a final 50 µs low. Data: DHT22 humidity·10 and
    /// temperature·10 (bit 15 = sign) as 16-bit words; DHT11 integer and tenths bytes (bit 7 of the
    /// temperature tenths = sign on newer DHT11s); then the 8-bit sum. Set <see cref="Temperature"/> (°C)
    /// and <see cref="Humidity"/> (%RH); <see cref="Fail"/> makes it stop answering.
    /// </summary>
    public class DHT : IGPIOReceiver
    {
        public DHT(IMachine machine, string model = "DHT22")
        {
            this.machine = machine;
            Model = model.ToUpperInvariant();
            Data = new GPIO();
            waveform = new PinWaveform(machine, Data);
            Reset();
        }

        public GPIO Data { get; }

        public string Model { get; }

        public double Temperature { get; set; } = 23.5;
        public double Humidity { get; set; } = 45.2;
        public bool Fail { get; set; }

        /// <summary>Number of completed readings.</summary>
        public int Readings { get; private set; }

        public void Reset()
        {
            waveform.Cancel();
            Data.Set(true);
            lowSince = -1;
            Readings = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                return;
            }
            var now = PartTime.Now(machine);
            if(!value)
            {
                lowSince = now;
                return;
            }
            if(lowSince < 0)
            {
                return;
            }
            var low = now - lowSince;
            lowSince = -1;
            if(low < 0.0005 || Fail || waveform.Running)
            {
                return;
            }
            Respond();
        }

        private byte[] Frame()
        {
            var b = new byte[5];
            if(Model == "DHT11")
            {
                var h = Math.Max(0, Math.Min(99.9, Humidity));
                var t = Math.Abs(Temperature);
                b[0] = (byte)Math.Floor(h);
                b[1] = (byte)Math.Round((h - Math.Floor(h)) * 10);
                b[2] = (byte)Math.Floor(t);
                b[3] = (byte)(Math.Round((t - Math.Floor(t)) * 10) % 10);
                if(Temperature < 0)
                {
                    b[3] |= 0x80;
                }
            }
            else
            {
                var h = (int)Math.Round(Math.Max(0, Math.Min(100, Humidity)) * 10);
                var t = (int)Math.Round(Math.Abs(Temperature) * 10);
                b[0] = (byte)(h >> 8);
                b[1] = (byte)h;
                b[2] = (byte)((t >> 8) & 0x7F);
                b[3] = (byte)t;
                if(Temperature < 0)
                {
                    b[2] |= 0x80;
                }
            }
            b[4] = (byte)(b[0] + b[1] + b[2] + b[3]);
            return b;
        }

        private void Respond()
        {
            var segments = new List<(double, bool)> { (80e-6, false), (80e-6, true) };
            foreach(var x in Frame())
            {
                for(var i = 7; i >= 0; i--)
                {
                    segments.Add((50e-6, false));
                    segments.Add((((x >> i) & 1) != 0 ? 70e-6 : 26e-6, true));
                }
            }
            segments.Add((50e-6, false));
            segments.Add((1e-6, true));
            waveform.Play(segments, () => Readings++, startDelay: 30e-6);
        }

        private readonly IMachine machine;
        private readonly PinWaveform waveform;
        private double lowSince;
    }
}
