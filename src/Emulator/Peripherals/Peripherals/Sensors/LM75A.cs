//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// NXP LM75A temperature sensor and thermostat, -55 to 125 °C, I2C 0x48 to 0x4F by A2..A0. Register for register the
    /// PCT2075 without its idle-time register: the pointer has two bits.
    /// <list type="bullet">
    /// <item>00 temperature (11 bits and a sign on the left, 0.125 °C), 01 configuration (one byte: shutdown 0,
    /// OS comparator/interrupt 1, OS polarity 2, fault queue 4..3 = 1, 2, 4, 6), 02 Thyst = 75 °C, 03 Tos = 80 °C (9 bits,
    /// 0.5 °C). No identity register.</item>
    /// <item>Converts every 100 ms; shutdown stops it and keeps the last value.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is OS, active low unless the polarity bit is set. Comparator mode: active
    /// above Tos, inactive below Thyst, each after the fault queue's count of conversions in a row. Interrupt mode: active
    /// at those crossings, inactive after any register is read.</item>
    /// </list>
    /// The first conversion after power-on comes after 28 ms, as the PCT2075's: the LM75A's data sheet gives the 100 ms period
    /// only. The LM75B has the same registers.
    /// </summary>
    [Chip("LM75A", 0x48)]
    public class LM75A : PCT2075
    {
        public LM75A(IMachine machine) : base(machine)
        {
        }

        protected override int Address(byte first) => first & 0x03;
    }
}
