//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// My-Semi MY9291 (4 channels) / MY9231 (3 channels) LED drivers with the two-wire DI / DCKI interface, as in
    /// smart bulbs (Ai-Thinker, Sonoff B1); <c>chips</c> in a chain. The maker's data sheet is Chinese-only and was not
    /// read; the protocol is the one of the driver people use, my92xx (MaiKe Labs / Xose Pérez; read for facts only):
    /// GPIO inputs 0 = DI, 1 = DCKI.
    /// <list type="bullet">
    /// <item>Data: DI is taken at both edges of DCKI (the driver sets a bit, raises DCKI, sets the next bit, lowers DCKI),
    /// MSB first, all channels of the chain in one stream.</item>
    /// <item>DI pulses with DCKI held low: 8 pulses latch the shifted duty data ("stored on the 8th falling edge"); 12
    /// pulses switch the chips to command mode (on the 12th rising edge); in command mode, one command byte per chip,
    /// then 16 pulses store it (14th falling edge) and return to duty mode (16th falling edge). A DCKI edge ends a
    /// pulse group; a 9th pulse undoes the 8-pulse latch (the 12- and 16-pulse groups pass 8 on their way).</item>
    /// <item>Command byte (the driver's packed bit field, LSB first): bit 0 scatter (0 APDM, 1 PWM), bits 2-1
    /// frequency divider (1, 4, 16, 64), bits 4-3 bit width (0 = 16, 1 = 14, 2 = 12, 3 = 8 bits), bit 5 reaction (0
    /// fast, 1 slow), bit 6 one-shot, bit 7 reserved. The power-up command is not given by the sources: 8-bit width
    /// (the driver's default command) is assumed until a command is stored.</item>
    /// <item>Channel order: the values sent first move furthest down the chain; <see cref="Duty"/>(chip, channel) counts
    /// chip 0 as the one wired to the MCU, so the k-th value sent (0-based) is chip chips-1-k/n, channel k mod n.</item>
    /// </list>
    /// <see cref="Duty"/> = value / (2^width - 1), <see cref="Value"/>, <see cref="BitWidth"/>(chip),
    /// <see cref="Command"/>(chip), <see cref="Latches"/>, <see cref="CommandsStored"/>.
    /// </summary>
    public class MY92xx : IGPIOReceiver
    {
        public MY92xx(IMachine machine, string chip = "MY9291", int chips = 1)
        {
            Chip = chip.ToUpperInvariant();
            if(Chip != "MY9291" && Chip != "MY9231")
            {
                throw new ConstructionException("MY92xx: chip is MY9291 or MY9231");
            }
            if(chips < 1 || chips > 32)
            {
                throw new ConstructionException("MY92xx: chips is 1..32");
            }
            Chips = chips;
            Channels = Chip == "MY9291" ? 4 : 3;
            values = new int[chips, Channels];
            commands = new int[chips];
            Reset();
        }

        public string Chip { get; }
        public int Chips { get; }
        public int Channels { get; }
        public int Latches { get; private set; }
        public int CommandsStored { get; private set; }
        public bool CommandMode { get; private set; }

        public int Command(int chip) => commands[chip];

        public int BitWidth(int chip)
        {
            switch((commands[chip] >> 3) & 3)
            {
            case 0: return 16;
            case 1: return 14;
            case 2: return 12;
            default: return 8;
            }
        }

        public int Value(int chip, int channel) => values[chip, channel];

        public double Duty(int chip, int channel) => values[chip, channel] / (double)((1 << BitWidth(chip)) - 1);

        public void Reset()
        {
            bits.Clear();
            Array.Clear(values, 0, values.Length);
            for(var c = 0; c < Chips; c++)
            {
                commands[c] = 0x18;
            }
            di = dcki = false;
            pulses = 0;
            CommandMode = false;
            Latches = CommandsStored = 0;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 1)
            {
                if(value == dcki)
                {
                    return;
                }
                dcki = value;
                pulses = 0;
                undo = null;
                bits.Add(di);
                if(bits.Count > 4096)
                {
                    bits.RemoveRange(0, bits.Count - 4096);
                }
                return;
            }
            if(number != 0 || value == di)
            {
                return;
            }
            di = value;
            if(dcki)
            {
                return;
            }
            if(value)
            {
                if(++pulses == 9 && !CommandMode && undo != null)
                {
                    // more than 8 pulses: it was not a latch (the 12-pulse command entry passes 8 on its way)
                    Array.Copy(undo, values, undo.Length);
                    Latches--;
                    undo = null;
                }
                if(pulses == 12 && !CommandMode)
                {
                    CommandMode = true;
                    bits.Clear();
                }
                return;
            }
            // falling edge of a DI pulse
            if(pulses == 8 && !CommandMode)
            {
                LatchDuty();
            }
            else if(pulses == 14 && CommandMode)
            {
                StoreCommand();
            }
            else if(pulses == 16 && CommandMode)
            {
                CommandMode = false;
                bits.Clear();
            }
        }

        private void LatchDuty()
        {
            undo = (int[,])values.Clone();
            var widths = Enumerable.Range(0, Chips).Select(BitWidth).ToArray();
            var total = widths.Sum() * Channels;
            if(bits.Count >= total)
            {
                var pos = bits.Count - total;
                var k = 0;
                for(var c = Chips - 1; c >= 0; c--)
                {
                    for(var ch = 0; ch < Channels; ch++, k++)
                    {
                        var v = 0;
                        for(var b = 0; b < widths[c]; b++)
                        {
                            v = v << 1 | (bits[pos++] ? 1 : 0);
                        }
                        values[c, ch] = v;
                    }
                }
            }
            Latches++;
            bits.Clear();
        }

        private void StoreCommand()
        {
            if(bits.Count >= 8 * Chips)
            {
                var pos = bits.Count - 8 * Chips;
                for(var c = Chips - 1; c >= 0; c--)
                {
                    var v = 0;
                    for(var b = 0; b < 8; b++)
                    {
                        v = v << 1 | (bits[pos++] ? 1 : 0);
                    }
                    commands[c] = v;
                }
                CommandsStored++;
            }
        }

        private readonly List<bool> bits = new List<bool>();
        private readonly int[,] values;
        private readonly int[] commands;
        private int[,] undo;
        private bool di, dcki;
        private int pulses;
    }
}
