//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Parts;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Catnip Electronics Chirp! / I2C soil moisture sensor (Miceuz's open design, an ATtiny with its own firmware): capacitance
    /// of the probe (relative moisture), temperature from a thermistor and light from the reverse-biased LED, on I2C at 0x20.
    /// <list type="bullet">
    /// <item>The master writes a command byte, then reads: 00h GET_CAPACITANCE (2 bytes), 01h SET_ADDRESS (1 byte written),
    /// 02h GET_ADDRESS (1), 03h MEASURE_LIGHT (no data), 04h GET_LIGHT (2), 05h GET_TEMPERATURE (2), 06h RESET, 07h GET_VERSION
    /// (1), 08h SLEEP, 09h GET_BUSY (1). 16-bit values are sent high byte first.</item>
    /// <item>GET_CAPACITANCE and GET_TEMPERATURE answer the value of the previous measurement and then start a new one; GET_BUSY
    /// is 1 while a capacitance, temperature or light measurement runs. So a current value is: read, wait for busy 0, read.</item>
    /// <item>Capacitance: relative counts (the firmware sends 1023 − (high − low) of two ADC conversions), about 290..310 in free
    /// air at 5 V, higher when wetter. Temperature: tenths of a degree Celsius. Light: the time the LED takes to discharge in
    /// timer counts (clk/64); more light gives fewer counts, 65535 on a timer overflow (dark); 0 before the first measurement; a
    /// read during a measurement gives the previous result.</item>
    /// <item>SET_ADDRESS needs the same address written twice in a row (firmware 2.6); it goes to the EEPROM and GET_ADDRESS reads
    /// it back; the part uses it after a reset.</item>
    /// </list>
    /// Sources: the project README (register table, byte order, units, the read-twice rule) and src/main.c (FIRMWARE_VERSION 26h,
    /// the command handling, the light timer, default address 20h) of github.com/Miceuz/i2c-moisture-sensor.
    /// Chosen here, not stated in the sources: how long a capacitance and a temperature measurement take (1 ms each here); the
    /// clock of the timer (8 MHz, so a light measurement takes <see cref="Light"/> × 8 µs, at most 0.52 s); the values a first read
    /// after power-on gives (0); that temperatures below 0 are two's complement; that a reset keeps the last results. Not
    /// modelled: the new I2C address taking effect (the model stays at the address it was registered at), sleep (the part wakes
    /// on the next access), the LED.
    /// </summary>
    [Chip("CHIRP", 0x20)]
    public class CHIRP : SensorChip
    {
        public CHIRP(IMachine machine, int version = 0x26) : base(machine)
        {
            this.version = version;
            Reset();
        }

        /// <summary>Relative moisture: the counts the firmware reports (1023 − (high − low)).</summary>
        [Measures("counts", 0, 1023)] public double Capacitance { get; set; } = 300;

        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;

        /// <summary>Discharge time of the LED in timer counts: lower is brighter, 65535 is dark.</summary>
        [Measures("counts", 0, 65535)] public double Light { get; set; } = 20000;

        /// <summary>The address in the EEPROM (GET_ADDRESS).</summary>
        public int StoredAddress => storedAddress;

        public bool Busy => Now < capacitanceDone || Now < temperatureDone || Now < lightDone;

        public override void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            command = data[0];
            answerAt = -1;                                              // a new command: a new answer
            if(command != SetAddress)
            {
                candidate = -1;                                         // any other command cancels an address change
            }
            switch(command)
            {
            case SetAddress:
                if(data.Length >= 2)
                {
                    var wanted = data[1];
                    if(wanted >= 1 && wanted <= 127)
                    {
                        if(wanted == candidate)
                        {
                            storedAddress = wanted;
                            candidate = -1;
                        }
                        else
                        {
                            candidate = wanted;
                        }
                    }
                }
                break;
            case MeasureLight:
                if(Now >= lightDone)
                {
                    var counts = Clamp(Light, 0, 65535);
                    lightDone = Now + counts * TimerTick + 100e-6;
                    pendingLight = counts;
                    lightPending = true;
                }
                break;
            case ResetCommand:
                capacitanceDone = temperatureDone = lightDone = 0;
                break;
            }
        }

        public override byte[] Read(int count = 1)
        {
            if(answerAt < 0)
            {
                Answer();                                               // the first byte read after the command
            }
            var bytes = new byte[count];
            for(var i = 0; i < count; i++)
            {
                bytes[i] = answerAt < answer.Length ? answer[answerAt++] : (byte)0xFF;
            }
            return bytes;
        }

        private void Answer()
        {
            answerAt = 0;
            Settle();
            int value;
            var wide = true;
            switch(command)
            {
            case GetCapacitance:
                value = capacitance;
                capacitance = Clamp(Capacitance, 0, 65535);             // the new measurement
                capacitanceDone = Now + MeasureTime;
                break;
            case GetTemperature:
                value = temperature & 0xFFFF;
                temperature = Clamp(Temperature * 10, -32768, 32767);
                temperatureDone = Now + MeasureTime;
                break;
            case GetLight:
                value = light;
                break;
            case GetAddress:
                value = storedAddress;
                wide = false;
                break;
            case GetVersion:
                value = version;
                wide = false;
                break;
            case GetBusy:
                value = Busy ? 1 : 0;
                wide = false;
                break;
            default:
                value = 0xFFFF;
                break;
            }
            answer = wide ? new[] { (byte)(value >> 8), (byte)value } : new[] { (byte)value };
        }

        protected override void PowerOn()
        {
            command = 0;
            answerAt = -1;
            answer = new byte[0];
            candidate = -1;
            storedAddress = 0x20;
            capacitance = temperature = light = 0;
            capacitanceDone = temperatureDone = lightDone = 0;
            lightPending = false;
        }

        protected override void Sample()
        {
        }

        private void Settle()
        {
            if(lightPending && Now >= lightDone)
            {
                light = pendingLight;
                lightPending = false;
            }
        }

        private readonly int version;
        private int command, candidate, storedAddress, capacitance, temperature, light, pendingLight;
        private double capacitanceDone, temperatureDone, lightDone;
        private bool lightPending;
        private byte[] answer = new byte[0];
        private int answerAt;

        private const double MeasureTime = 1e-3;
        private const double TimerTick = 64 / 8e6;

        private const int GetCapacitance = 0x00;
        private const int SetAddress = 0x01;
        private const int GetAddress = 0x02;
        private const int MeasureLight = 0x03;
        private const int GetLight = 0x04;
        private const int GetTemperature = 0x05;
        private const int ResetCommand = 0x06;
        private const int GetVersion = 0x07;
        private const int GetBusy = 0x09;
    }
}
