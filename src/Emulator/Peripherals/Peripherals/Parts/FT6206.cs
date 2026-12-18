//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Sensors;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// FocalTech FT6206 / FT6236 / FT6336U self-capacitive touch controller (Adafruit's 2.8 inch capacitive TFT shield and
    /// many small panels), I2C address 0x38 (Adafruit_FT6206), 8-bit registers behind an address byte that counts up.
    /// Working mode register map of the FT6x06 application note (section 3): DEV_MODE 00, GEST_ID 01, TD_STATUS 02
    /// (points, 1-2), per point (P1 from 03, P2 from 09) XH (event flag 7:6 - 00 press down, 01 lift up, 10 contact,
    /// 11 no event - and X[11:8]), XL, YH (touch ID 7:4, Y[11:8]), YL, WEIGHT, MISC (area 7:4); unused point registers
    /// read 0xFF; TH_GROUP 80, TH_DIFF 85, CTRL 86 (default 01), TIMEENTERMONITOR 87 (0A), PERIODACTIVE 88,
    /// PERIODMONITOR 89 (28), gesture parameters 91-96 (0A 19 19 19 19 32), LIB_VER A1/A2, CIPHER A3 (06 FT6206, the
    /// chip ID; 36 FT6236 and 64 FT6336U from Adafruit's library: <paramref name="variant"/>), G_MODE A4 (default 01:
    /// trigger), PWR_MODE A5, FIRMID A6, FOCALTECH_ID A8 = 11, RELEASE_CODE_ID AF = 01, STATE BC = 01.
    /// INT (<see cref="SensorChip.Interrupt"/>, low active): in polling mode (G_MODE 00) low while a finger is down; in
    /// trigger mode a low pulse with each report (here: each change given by <see cref="Touch"/>, <see cref="TouchPoints"/>,
    /// <see cref="Release"/>).
    /// Not stated in the note, chosen here: the report period of trigger mode (a pulse per change, 1 ms long), LIB_VER and
    /// FIRMID values (0x30 0x03, 0x10), weight 0x40 and area 0x10 of a finger, the report after a lift (TD_STATUS 0 and
    /// P1 with the lift-up flag at the last place).
    /// </summary>
    public class FT6206 : RegisterChip
    {
        public FT6206(IMachine machine, string variant = "FT6206") : base(machine)
        {
            switch(variant.ToUpperInvariant())
            {
            case "FT6206": cipher = 0x06; break;
            case "FT6236": cipher = 0x36; break;
            case "FT6336U": cipher = 0x64; break;
            default: throw new ArgumentException("variant: FT6206, FT6236 or FT6336U");
            }
            Reset();
        }

        public int Points => points.Count;

        /// <summary>INT pulses so far (trigger mode).</summary>
        public int Pulses { get; private set; }

        public void Touch(int x, int y) => TouchPoints($"{x},{y}");

        /// <summary>One or two fingers, "x,y" or "x,y;x,y"; an empty string lifts them.</summary>
        public void TouchPoints(string list)
        {
            var fresh = new List<Tuple<int, int>>();
            foreach(var p in (list ?? "").Split(new[] { ';' }, StringSplitOptions.RemoveEmptyEntries).Take(2))
            {
                var xy = p.Split(',');
                fresh.Add(Tuple.Create(int.Parse(xy[0].Trim()), int.Parse(xy[1].Trim())));
            }
            if(fresh.Count == 0 && points.Count > 0)
            {
                lifted = points[0];
            }
            newlyDown = points.Count == 0 && fresh.Count > 0;
            points = fresh;
            Report();
        }

        public void Release() => TouchPoints("");

        protected override void PowerOn()
        {
            for(var r = 0x03; r <= 0x0E; r++)
            {
                Registers[r] = 0xFF;
            }
            Registers[0x86] = 0x01;
            Registers[0x87] = 0x0A;
            Registers[0x89] = 0x28;
            Registers[0x91] = 0x0A;
            Registers[0x92] = Registers[0x93] = Registers[0x94] = Registers[0x95] = 0x19;
            Registers[0x96] = 0x32;
            Registers[0xA1] = 0x30;
            Registers[0xA2] = 0x03;
            Registers[0xA3] = cipher;
            Registers[0xA4] = 0x01;
            Registers[0xA6] = 0x10;
            Registers[0xA8] = 0x11;
            Registers[0xAF] = 0x01;
            Registers[0xBC] = 0x01;
            points = new List<Tuple<int, int>>();
            lifted = null;
            Pulses = 0;
            Interrupt.Set(true);
        }

        protected override void Sample()
        {
        }

        protected override byte ReadRegister(int register)
        {
            if(register == 0x02)
            {
                return (byte)points.Count;
            }
            if(register >= 0x03 && register <= 0x0E)
            {
                var n = (register - 0x03) / 6;
                var field = (register - 0x03) % 6;
                Tuple<int, int> p;
                int flag;
                if(n < points.Count)
                {
                    p = points[n];
                    flag = newlyDown ? 0 : 2;
                }
                else if(n == 0 && lifted != null)
                {
                    p = lifted;
                    flag = 1;
                }
                else
                {
                    return 0xFF;
                }
                switch(field)
                {
                case 0: return (byte)(flag << 6 | (p.Item1 >> 8 & 0x0F));
                case 1: return (byte)p.Item1;
                case 2: return (byte)(n << 4 | (p.Item2 >> 8 & 0x0F));
                case 3: return (byte)p.Item2;
                case 4: return 0x40;
                default: return 0x10;
                }
            }
            return Registers[register];
        }

        protected override void WriteRegister(int register, byte value)
        {
            switch(register)
            {
            case 0x01: case 0x02: case 0xA1: case 0xA2: case 0xA3: case 0xA6: case 0xA8: case 0xAF:
                return;    // read-only
            }
            if(register >= 0x03 && register <= 0x0E)
            {
                return;
            }
            Registers[register] = value;
            Level();
        }

        private void Report()
        {
            if(Registers[0xA4] == 0x00)
            {
                Level();
                return;
            }
            Pulses++;
            Interrupt.Set(false);
            PartTime.After(machine, 0.001, () => Interrupt.Set(true));
        }

        private void Level()
        {
            if(Registers[0xA4] == 0x00)
            {
                Interrupt.Set(points.Count == 0);
            }
        }

        private readonly byte cipher;
        private List<Tuple<int, int>> points = new List<Tuple<int, int>>();
        private Tuple<int, int> lifted;
        private bool newlyDown;
    }
}
