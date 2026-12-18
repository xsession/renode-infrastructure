//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
//
using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// Texas Instruments TMP1075 temperature sensor, -55 to 125 °C, I2C 0x48-0x4F with A2..A0 at GND/V+ (0x40-0x5F with A1/A0
    /// also on SDA/SCL). From the data sheet SBOS854F:
    /// <list type="bullet">
    /// <item>TEMP 00: 12 bits two's complement in bits 15..4, 0.0625 °C; reads 0 until the first conversion.</item>
    /// <item>CFGR 01, 16 bits, reset 00FF: OS 15 (one-shot in shutdown, reads 0), R 14..13 (27.5/55/110/220 ms), F 12..11
    /// (1/2/3/4 faults), POL 10 (1 active high), TM 9 (0 comparator, 1 interrupt), SD 8; bits 7..0 read FF. A write of a
    /// single byte goes to bits 15..8 (LM75/TMP75 compatible); a read of one byte gives them too.</item>
    /// <item>LLIM 02 (reset 4B00, 75 °C) and HLIM 03 (5000, 80 °C), DIEID 0F = 7500.</item>
    /// <item>ALERT (<see cref="SensorChip.Interrupt"/>, active low after power-on): comparator mode sets it at or above HLIM for F
    /// conversions and releases it below LLIM; interrupt mode sets it on either crossing and a register read releases it.</item>
    /// </list>
    /// The one-shot conversion takes 5.5 ms (typical). The model latches the value at the end of each period R; the moment
    /// inside the period at which the real chip converts is not modelled. Unused register addresses read 0 (not stated).
    /// </summary>
    [Chip("TMP1075", 0x48)]
    public class TMP1075 : WordChip
    {
        public TMP1075(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("degC", -55.0, 125.0)] public double Temperature { get; set; } = 25;

        protected override bool InterruptUsed => true;

        public override void Write(byte[] data)
        {
            foreach(var value in data)
            {
                if(!addressed)
                {
                    addressed = true;
                    target = value & 0x0F;
                    written = 0;
                }
                else
                {
                    if(written == 0)
                    {
                        firstByte = value;
                    }
                    written++;
                }
            }
            base.Write(data);
        }

        public override void FinishTransmission()
        {
            if(addressed && written == 1 && target == Config)
            {
                WriteRegister(Config, firstByte << 8 | 0xFF);
            }
            addressed = false;
            written = 0;
            base.FinishTransmission();
        }

        protected override int Address(byte first) => first & 0x0F;

        protected override void PowerOn()
        {
            addressed = false;
            written = 0;
            active = over = false;
            faults = 0;
            Registers[Config] = 0x00FF;
            Registers[Low] = 0x4B00;
            Registers[High] = 0x5000;
            Registers[DieId] = 0x7500;
            Continuous(Cycle);
            ShowPin();
        }

        protected override int ReadRegister(int register)
        {
            if((Registers[Config] & 0x0200) != 0 && active)
            {
                active = false;
                ShowPin();
            }
            return register <= High || register == DieId ? Registers[register] : 0;
        }

        protected override void WriteRegister(int register, int value)
        {
            switch(register)
            {
            case Config:
                Registers[Config] = value & 0x7F00 | 0x00FF;
                if((value & 0x0100) != 0)
                {
                    if((value & 0x8000) != 0)
                    {
                        Single(OneShotTime);
                    }
                    else
                    {
                        StopSampling();
                    }
                }
                else
                {
                    Continuous(Cycle);                              // a new rate starts a new period
                }
                ShowPin();
                break;
            case Low:
            case High:
                Registers[register] = value & 0xFFF0;
                break;
            }
        }

        protected override void Sample()
        {
            Registers[Temp] = Signed(Temperature * 16, 12) << 4;
            var raw = (short)Registers[Temp];
            var crossed = over ? raw < (short)Registers[Low] : raw >= (short)Registers[High];
            faults = crossed ? faults + 1 : 0;
            if(faults >= (Registers[Config] >> 11 & 3) + 1)
            {
                over = !over;
                faults = 0;
                active = over || (Registers[Config] & 0x0200) != 0;
            }
            ShowPin();
        }

        private void ShowPin()
        {
            Interrupt.Set(active == ((Registers[Config] & 0x0400) != 0));
        }

        private double Cycle => new[] { 0.0275, 0.055, 0.11, 0.22 }[Registers[Config] >> 13 & 3];

        private bool addressed, active, over;
        private int target, written, firstByte, faults;

        private const int Temp = 0x00;
        private const int Config = 0x01;
        private const int Low = 0x02;
        private const int High = 0x03;
        private const int DieId = 0x0F;
        private const double OneShotTime = 0.0055;
    }
}
