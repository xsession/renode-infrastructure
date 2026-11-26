//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Sensor;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// NXP LM75B I2C temperature sensor: pointer register, Temp (11-bit, 0.125 C, two bytes MSB first), Conf, Thyst and
    /// Tos (9-bit, 0.5 C). <see cref="Temperature"/> sets the reading.
    /// </summary>
    public class LM75B : II2CPeripheral, ITemperatureSensor
    {
        public LM75B()
        {
            Reset();
        }

        public decimal Temperature { get; set; }

        public void Reset()
        {
            pointer = 0;
            conf = 0;
            thyst = 75 * 2 << 7;
            tos = 80 * 2 << 7;
            Temperature = 25;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0] & 3;
            if(data.Length < 2)
            {
                return;
            }
            switch(pointer)
            {
            case 1: conf = data[1]; break;
            case 2: thyst = Word(data); break;
            case 3: tos = Word(data); break;
            }
        }

        public byte[] Read(int count = 1)
        {
            int v;
            switch(pointer)
            {
            case 0: v = ((int)Math.Round(Temperature * 8) & 0x7FF) << 5; break;
            case 1: return Fill(new[] { (byte)conf }, count);
            case 2: v = thyst; break;
            default: v = tos; break;
            }
            return Fill(new[] { (byte)(v >> 8), (byte)v }, count);
        }

        public void FinishTransmission()
        {
        }

        private static int Word(byte[] d) => d.Length > 2 ? (d[1] << 8 | d[2]) & 0xFF80 : d[1] << 8;

        private static byte[] Fill(byte[] src, int count)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = src[i % src.Length];
            }
            return r;
        }

        private int pointer, conf, thyst, tos;
    }

    /// <summary>
    /// Freescale MMA7660FC I2C 3-axis accelerometer (+-1.5 g, 6-bit, 21.33 counts/g): XOUT, YOUT, ZOUT (with the Alert
    /// bit clear), TILT, SRST, SPCNT, INTSU, MODE, SR, PDET, PD; reads auto-increment. <see cref="X"/>, <see cref="Y"/>,
    /// <see cref="Z"/> set the acceleration in g.
    /// </summary>
    public class MMA7660 : II2CPeripheral
    {
        public MMA7660()
        {
            Reset();
        }

        public double X { get; set; }
        public double Y { get; set; }
        public double Z { get; set; }

        public void Reset()
        {
            pointer = 0;
            Array.Clear(regs, 0, regs.Length);
            X = Y = 0;
            Z = 1;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0] & 0xF;
            for(var i = 1; i < data.Length && pointer < 11; i++)
            {
                if(pointer >= 4)
                {
                    regs[pointer] = data[i];
                }
                pointer++;
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = Register(pointer);
                pointer = (pointer + 1) % 11;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private byte Register(int n)
        {
            switch(n)
            {
            case 0: return Axis(X);
            case 1: return Axis(Y);
            case 2: return Axis(Z);
            case 3: return (byte)(Z >= 0 ? 0x01 : 0x02);        // BaFro: front / back
            default: return regs[n];
            }
        }

        private static byte Axis(double g) => (byte)((int)Math.Max(-32, Math.Min(31, Math.Round(g * 21.33))) & 0x3F);

        private int pointer;
        private readonly byte[] regs = new byte[11];
    }
}
