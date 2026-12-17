//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Parts;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// ams CCS811 indoor air quality sensor (eCO2 and TVOC), I2C 0x5A (ADDR low) or 0x5B. The registers are
    /// mailboxes: a register keeps its number while its bytes are read, so ALG_RESULT_DATA gives eight of them.
    /// <list type="bullet">
    /// <item>After power-on or the reset sequence (FF 11 E5 72 8A) the boot loader runs: STATUS is 0x10 (a valid
    /// application) and a write of F4 alone starts the application, STATUS 0x90.</item>
    /// <item>MEAS_MODE: drive mode 0 idle, 1 every second, 2 every 10 s, 3 every 60 s, 4 every 250 ms (raw data
    /// only); bit 3 lets nINT go low with new data, bit 2 only when eCO2 leaves the band of THRESHOLDS. Reading
    /// ALG_RESULT_DATA clears DATA_READY and releases nINT.</item>
    /// <item>A wrong register or mode sets ERROR_ID and the error bit of STATUS; reading ERROR_ID clears both.</item>
    /// <item>Input 0 is nWAKE (high: asleep, the chip does not answer; a pin that is never driven counts as tied
    /// low). <see cref="Interrupt"/> is nINT.</item>
    /// </list>
    /// The readings are the values set from outside. Warm-up, the moving baseline and the effect of ENV_DATA are
    /// not modelled; BASELINE keeps what is written to it.
    /// </summary>
    [Chip("CCS811", 0x5A)]
    public class CCS811 : II2CPeripheral, IGPIOReceiver
    {
        public CCS811(IMachine machine)
        {
            this.machine = machine;
            Interrupt = new GPIO();
            Reset();
        }

        /// <summary>Equivalent CO2 in ppm, 400 to 8192.</summary>
        [Measures("ppm", 400, 8192)] public double eCO2 { get; set; } = 400;
        /// <summary>Volatile organic compounds in ppb, 0 to 1187.</summary>
        [Measures("ppb", 0, 1187)] public double TVOC { get; set; }
        public GPIO Interrupt { get; }
        public bool ApplicationRuns => application;
        public bool InterruptActive => !Interrupt.IsSet;
        public int DriveMode => measure >> 4 & 7;

        public void Reset()
        {
            application = asleep = false;
            environment = new byte[] { 0x64, 0x00, 0x64, 0x00 };       // 50 %RH, 25 °C
            thresholds = new byte[] { 0x05, 0xDC, 0x09, 0xC4, 0x32 };  // 1500 and 2500 ppm
            baseline = new byte[] { 0x84, 0x7B };
            measure = errors = index = register = 0;
            nextSample = double.MaxValue;
            ready = false;
            band = -1;
            generation++;
            Interrupt.Set(true);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                asleep = value;
            }
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0 || asleep)
            {
                return;
            }
            Update();
            register = data[0];
            index = 0;
            var payload = new byte[data.Length - 1];
            Array.Copy(data, 1, payload, 0, payload.Length);
            if(register == (int)Registers.ApplicationStart)
            {
                application = true;
                return;
            }
            if(payload.Length == 0)
            {
                return;                                                // only the register's number, for a read
            }
            if(register == (int)Registers.SoftwareReset)
            {
                if(payload.Length >= 4 && payload[0] == 0x11 && payload[1] == 0xE5 && payload[2] == 0x72 && payload[3] == 0x8A)
                {
                    Reset();
                }
                return;
            }
            if(!application)
            {
                Fail(Errors.WriteRegister);                            // the boot loader has no such register
                return;
            }
            switch((Registers)register)
            {
            case Registers.MeasureMode:
                if((payload[0] >> 4 & 7) > 4)
                {
                    Fail(Errors.MeasureMode);
                    break;
                }
                measure = payload[0] & 0x7C;
                nextSample = DriveMode == 0 ? double.MaxValue : PartTime.Now(machine) + Period;
                Schedule();
                break;
            case Registers.EnvironmentData:
                Array.Copy(payload, environment, Math.Min(payload.Length, environment.Length));
                break;
            case Registers.Thresholds:
                Array.Copy(payload, thresholds, Math.Min(payload.Length, thresholds.Length));
                break;
            case Registers.Baseline:
                Array.Copy(payload, baseline, Math.Min(payload.Length, baseline.Length));
                break;
            default:
                Fail(Errors.WriteRegister);
                break;
            }
        }

        public byte[] Read(int count = 1)
        {
            var answer = new byte[count];
            if(asleep)
            {
                for(var i = 0; i < count; i++)
                {
                    answer[i] = 0xFF;
                }
                return answer;
            }
            Update();
            if(index == 0)
            {
                content = Content();
            }
            for(var i = 0; i < count; i++)
            {
                answer[i] = index < content.Length ? content[index] : (byte)0;
                index++;
            }
            return answer;
        }

        public void FinishTransmission()
        {
            index = 0;
        }

        private byte[] Content()
        {
            switch((Registers)register)
            {
            case Registers.Status:
                return new[] { Status };
            case Registers.HardwareId:
                return new byte[] { 0x81 };
            case Registers.HardwareVersion:
                return new byte[] { 0x12 };
            case Registers.BootVersion:
                return new byte[] { 0x10, 0x00 };
            case Registers.ApplicationVersion:
                return new byte[] { 0x20, 0x01 };
            case Registers.ErrorId:
                var found = (byte)errors;
                errors = 0;
                return new[] { found };
            }
            if(application)
            {
                switch((Registers)register)
                {
                case Registers.MeasureMode:
                    return new[] { (byte)measure };
                case Registers.Result:
                    var result = new byte[8];
                    sample.CopyTo(result, 0);
                    result[4] = Status;
                    result[5] = (byte)errors;
                    raw.CopyTo(result, 6);
                    ready = false;
                    Interrupt.Set(true);
                    return result;
                case Registers.RawData:
                    return raw;
                case Registers.Baseline:
                    return baseline;
                }
            }
            Fail(Errors.ReadRegister);
            return new byte[0];
        }

        private void Fail(Errors error)
        {
            this.Log(LogLevel.Warning, "Register 0x{0:X2}: {1} error", register, error);
            errors |= 1 << (int)error;
        }

        /// <summary>Take the samples that are due by now.</summary>
        private void Update()
        {
            var now = PartTime.Now(machine);
            while(now >= nextSample)
            {
                nextSample += Period;
                Sample();
            }
        }

        private void Sample()
        {
            var co2 = (int)Math.Round(Math.Max(400, Math.Min(8192, eCO2)));
            var tvoc = (int)Math.Round(Math.Max(0, Math.Min(1187, TVOC)));
            var current = 20;                                          // µA through the sensor
            var voltage = (int)Math.Round(1023 * Math.Max(0.2, Math.Min(0.95, 0.9 - (co2 - 400) / 12000.0)));
            raw = new[] { (byte)(current << 2 | voltage >> 8), (byte)voltage };
            if(DriveMode != 4)
            {
                sample = new[] { (byte)(co2 >> 8), (byte)co2, (byte)(tvoc >> 8), (byte)tvoc };
            }
            ready = true;
            var low = thresholds[0] << 8 | thresholds[1];
            var high = thresholds[2] << 8 | thresholds[3];
            var now = co2 < low ? 0 : co2 <= high ? 1 : 2;
            var moved = band >= 0 && now != band;
            band = now;
            if((measure & 0x08) != 0 && ((measure & 0x04) == 0 || moved))
            {
                Interrupt.Set(false);
            }
        }

        /// <summary>With the interrupt on, a sample is taken at its time even when the firmware sleeps.</summary>
        private void Schedule()
        {
            var mine = ++generation;
            if((measure & 0x08) == 0 || nextSample == double.MaxValue)
            {
                return;
            }
            PartTime.After(machine, Math.Max(1e-6, nextSample - machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds + 1e-6), () =>
            {
                if(mine == generation)
                {
                    Update();
                    Schedule();
                }
            });
        }

        private double Period => DriveMode == 1 ? 1 : DriveMode == 2 ? 10 : DriveMode == 3 ? 60 : 0.25;

        private byte Status => (byte)((application ? 0x80 : 0) | 0x10 | (ready ? 0x08 : 0) | (errors != 0 ? 0x01 : 0));

        private readonly IMachine machine;
        private bool application, asleep, ready;
        private int measure, errors, index, register, band, generation;
        private double nextSample;
        private byte[] environment, thresholds, baseline;
        private byte[] content = new byte[0];
        private byte[] sample = new byte[] { 0x01, 0x90, 0, 0 };
        private byte[] raw = new byte[2];

        private enum Errors
        {
            WriteRegister,
            ReadRegister,
            MeasureMode,
        }

        private enum Registers
        {
            Status = 0x00,
            MeasureMode = 0x01,
            Result = 0x02,
            RawData = 0x03,
            EnvironmentData = 0x05,
            Thresholds = 0x10,
            Baseline = 0x11,
            HardwareId = 0x20,
            HardwareVersion = 0x21,
            BootVersion = 0x23,
            ApplicationVersion = 0x24,
            ErrorId = 0xE0,
            ApplicationStart = 0xF4,
            SoftwareReset = 0xFF,
        }
    }
}
