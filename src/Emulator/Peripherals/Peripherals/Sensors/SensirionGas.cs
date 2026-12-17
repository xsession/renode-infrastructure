//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// What Sensirion's gas and particle sensors share: settings that a command writes with arguments and reads without,
    /// commands that keep the chip busy, and an interval measurement with a flag for new data. A busy chip does not
    /// acknowledge; here its commands are dropped with a warning.
    /// </summary>
    public abstract class SensirionNode : CommandChip
    {
        protected SensirionNode(IMachine machine) : base(machine)
        {
        }

        protected override void PowerOn()
        {
            settings.Clear();
            busyUntil = 0;
            Fresh = false;
            Interrupt.Set(false);
        }

        protected override void Sample()
        {
            Fresh = true;
            Interrupt.Set(true);
        }

        protected void Taken()
        {
            Fresh = false;
            Interrupt.Set(false);
        }

        protected bool IsBusy(int command)
        {
            if(Now >= busyUntil)
            {
                return false;
            }
            this.Log(LogLevel.Warning, "Command 0x{0:X4} came while the chip was busy", command);
            return true;
        }

        protected void Busy(double seconds)
        {
            Silence();
            busyUntil = Now + seconds;
        }

        /// <summary>With arguments: keep them. Without: answer with what is kept, or with the defaults.</summary>
        protected void Setting(int number, byte[] arguments, double delay, params int[] defaults)
        {
            if(arguments.Length == 0)
            {
                AnswerWords(delay, Kept(number, defaults));
                return;
            }
            var words = Words(arguments);
            if(words != null && words.Length == defaults.Length)
            {
                settings[number] = words;
            }
        }

        protected int[] Kept(int number, params int[] defaults) => settings.TryGetValue(number, out var words) ? words : defaults;

        protected void AnswerText(double delay, string text, int length)
        {
            var padded = text.PadRight(length, '\0');
            AnswerWords(delay, Enumerable.Range(0, length / 2).Select(i => padded[2 * i] << 8 | padded[2 * i + 1]).ToArray());
        }

        protected void Unknown(int command)
        {
            Silence();
            this.Log(LogLevel.Warning, "Command 0x{0:X4} is not modelled or not allowed now", command);
        }

        /// <summary>The words most of these chips use: T = -45 + 175 * n / 65535, RH = 100 * n / 65535.</summary>
        protected static int TemperatureWord(double celsius) => Unsigned((celsius + 45) / 175 * 65535, 16);
        protected static int HumidityWord(double percent) => Unsigned(percent / 100 * 65535, 16);

        protected bool Fresh { get; private set; }

        private readonly Dictionary<int, int[]> settings = new Dictionary<int, int[]>();
        private double busyUntil;

        protected static readonly int[] Serial = { 0x0000, 0x0184, 0x2A17 };
    }

    /// <summary>
    /// Sensirion SGP30 gas sensor, I2C 0x58: the CO2 equivalent and TVOC it computes, and its two raw signals.
    /// <list type="bullet">
    /// <item>Serial number 0x3682, feature set 0x202F = 0x0022. 0x2003 starts the air quality signals; for 15 s after it
    /// 0x2008 answers 400 ppm and 0 ppb. 0x2050 gives the raw signals, 0x2032 the self-test.</item>
    /// <item>The baseline (0x2015 / 0x201E) and the absolute humidity (0x2061) are kept but change nothing.</item>
    /// </list>
    /// The raw signals are set apart from the gas levels and do not follow them. The reset over the general call address
    /// cannot reach the model.
    /// </summary>
    [Chip("SGP30", 0x58)]
    public class SGP30 : SensirionNode
    {
        public SGP30(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("ppm", 400, 60000)] public double ECO2 { get; set; } = 450;
        [Measures("ppb", 0, 60000)] public double TVOC { get; set; } = 60;
        [Measures("ticks", 0, 65535)] public double HydrogenRaw { get; set; } = 13500;
        [Measures("ticks", 0, 65535)] public double EthanolRaw { get; set; } = 18500;

        protected override void PowerOn()
        {
            base.PowerOn();
            started = double.MaxValue;
        }

        protected override void Command(int command, byte[] arguments)
        {
            if(IsBusy(command))
            {
                return;
            }
            switch(command)
            {
            case 0x3682:
                AnswerWords(0.0005, Serial);
                break;
            case 0x202F:
                AnswerWords(0.002, 0x0022);
                break;
            case 0x2003:
                Busy(0.002);
                started = Now;
                break;
            case 0x2008:
                var settled = started != double.MaxValue && Now - started >= 15;
                AnswerWords(0.010, settled ? Math.Max(400, Unsigned(ECO2, 16)) : 400, settled ? Unsigned(TVOC, 16) : 0);
                break;
            case 0x2050:
                AnswerWords(0.020, Unsigned(HydrogenRaw, 16), Unsigned(EthanolRaw, 16));
                break;
            case 0x2032:
                AnswerWords(0.200, 0xD400);
                started = double.MaxValue;
                break;
            case 0x2015:
                // Written with TVOC first, read with CO2eq first.
                AnswerWords(0.010, Kept(0x201E, 0, 0).Reverse().ToArray());
                break;
            case 0x201E:
                Silence();
                Setting(command, arguments, 0, 0, 0);
                break;
            case 0x2061:
                Silence();
                Setting(command, arguments, 0, 0);
                break;
            default:
                Unknown(command);
                break;
            }
        }

        private double started;
    }

    /// <summary>
    /// Sensirion SGP40 and SGP41 (<c>variant: "SGP41"</c>) gas sensors, I2C 0x59. They give raw signals, 16-bit numbers that
    /// follow the logarithm of a resistance; the VOC and NOx index come from Sensirion's algorithm in the firmware.
    /// <list type="bullet">
    /// <item>SGP40: 0x260F with humidity and temperature measures in 30 ms. SGP41: 0x2612 conditions (it answers with the VOC
    /// signal), 0x2619 measures VOC and NOx; 50 ms. 0x280E self-test, 0x3615 heater off, 0x3682 serial number.</item>
    /// </list>
    /// <see cref="VocRaw"/> falls by about 870 each time the ethanol in clean air doubles, <see cref="NoxRaw"/> rises by
    /// about 1480 each time NO2 doubles. They are sent as they are set: the humidity compensation is not modelled.
    /// </summary>
    [Chip("SGP40", 0x59)]
    [Chip("SGP41", 0x59, "variant=SGP41")]
    public class SGP40 : SensirionNode
    {
        public SGP40(IMachine machine, string variant = "SGP40") : base(machine)
        {
            both = variant.ToUpperInvariant() == "SGP41";
            Reset();
        }

        [Measures("ticks", 0, 65535)] public double VocRaw { get; set; } = 30000;
        [Measures("ticks", 0, 65535)] public double NoxRaw { get; set; } = 15000;

        protected override void Command(int command, byte[] arguments)
        {
            if(IsBusy(command))
            {
                return;
            }
            if(command == 0x260F && !both || (command == 0x2612 || command == 0x2619) && both)
            {
                var words = Words(arguments);
                if(words == null || words.Length != 2)
                {
                    Silence();
                    this.Log(LogLevel.Warning, "A measurement needs humidity and temperature, each with its CRC");
                }
                else if(command == 0x2619)
                {
                    AnswerWords(0.050, Unsigned(VocRaw, 16), Unsigned(NoxRaw, 16));
                }
                else
                {
                    AnswerWords(both ? 0.050 : 0.030, Unsigned(VocRaw, 16));
                }
            }
            else if(command == 0x280E)
            {
                AnswerWords(both ? 0.320 : 0.250, 0xD400);
            }
            else if(command == 0x3615)
            {
                Silence();
            }
            else if(command == 0x3682)
            {
                AnswerWords(0.001, Serial);
            }
            else
            {
                Unknown(command);
            }
        }

        private readonly bool both;
    }

    /// <summary>
    /// Sensirion SCD30 CO2, humidity and temperature module, I2C 0x61.
    /// <list type="bullet">
    /// <item>0x0010 measures every interval (0x4600, 2 to 1800 s), 0x0104 stops; 0x0202 tells whether there are new data,
    /// 0x0300 reads them: CO2, temperature and humidity as three floating-point numbers. 3 ms between a command and its
    /// answer. 0xD304 resets.</item>
    /// <item>0x5403 temperature offset, 0x5102 altitude, 0x5306 self-calibration; 0x5204 calibrates to a known CO2: what it
    /// is off then is added from there on.</item>
    /// <item><see cref="SensorChip.Interrupt"/> is RDY, high while data wait to be read.</item>
    /// </list>
    /// The real chip keeps its settings and goes on measuring after a loss of power; the model starts as new. Altitude,
    /// ambient pressure and self-calibration change nothing. The Modbus and PWM interfaces are not modelled.
    /// </summary>
    [Chip("SCD30", 0x61)]
    public class SCD30 : SensirionNode
    {
        public SCD30(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("ppm", 0, 40000)] public double CO2 { get; set; } = 450;
        [Measures("degC", -40, 70)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 45;

        protected override void PowerOn()
        {
            base.PowerOn();
            correction = 0;
            values = new int[6];
        }

        protected override bool InterruptUsed => true;

        protected override void Command(int command, byte[] arguments)
        {
            switch(command)
            {
            case 0x0010:
                if(Words(arguments) is int[] pressure && pressure.Length == 1)
                {
                    Silence();
                    Continuous(Kept(0x4600, 2)[0]);
                }
                break;
            case 0x0104:
                Silence();
                StopSampling();
                break;
            case 0x4600:
                var interval = Words(arguments);
                if(interval != null && interval.Length == 1 && (interval[0] < 2 || interval[0] > 1800))
                {
                    this.Log(LogLevel.Warning, "The interval has to be 2 to 1800 s");
                    break;
                }
                Setting(command, arguments, Delay, 2);
                if(arguments.Length > 0 && Period > 0)
                {
                    Continuous(Kept(0x4600, 2)[0]);
                }
                break;
            case 0x0202:
                AnswerWords(Delay, Fresh ? 1 : 0);
                break;
            case 0x0300:
                AnswerWords(Delay, values);
                Taken();
                break;
            case 0x5306:
                Setting(command, arguments, Delay, 0);
                break;
            case 0x5204:
                Setting(command, arguments, Delay, 400);
                if(arguments.Length > 0)
                {
                    correction = Kept(0x5204, 400)[0] - CO2;
                }
                break;
            case 0x5403:
            case 0x5102:
                Setting(command, arguments, Delay, 0);
                break;
            case 0xD100:
                AnswerWords(Delay, 0x0342);
                break;
            case 0xD304:
                Reset();
                break;
            default:
                Unknown(command);
                break;
            }
        }

        protected override void Sample()
        {
            base.Sample();
            var i = 0;
            foreach(var value in new[] { Math.Max(0, CO2 + correction), Temperature - Kept(0x5403, 0)[0] / 100.0, Humidity })
            {
                var bits = BitConverter.ToInt32(BitConverter.GetBytes((float)value), 0);
                values[i++] = bits >> 16 & 0xFFFF;
                values[i++] = bits & 0xFFFF;
            }
        }

        private double correction;
        private int[] values;

        private const double Delay = 0.003;
    }

    /// <summary>
    /// Sensirion SCD40, SCD41 and SCD43 (<c>variant: "SCD41"</c>, ...) CO2, humidity and temperature sensors, I2C 0x62.
    /// <list type="bullet">
    /// <item>0x21B1 measures every 5 s, 0x21AC every 30 s, 0x3F86 stops and keeps the chip busy for 500 ms; 0xE4B8 tells
    /// whether there are data, 0xEC05 reads them once. While it measures only these and the ambient pressure (0xE000) are
    /// taken.</item>
    /// <item>SCD41 and SCD43: 0x219D one measurement (5 s), 0x2196 without CO2 (50 ms, the CO2 value is 0), 0x36E0 power
    /// down, 0x36F6 wake up. 0x202F tells the variant.</item>
    /// <item>The temperature offset (4 °C when new) stands for the board's own heat: <see cref="Temperature"/> is right with
    /// the offset it has when new, and another offset shifts what is read. 0x362F calibrates to a known CO2.</item>
    /// </list>
    /// Altitude, ambient pressure and self-calibration are kept but change nothing; the settings do not outlast a reset of
    /// the machine.
    /// </summary>
    [Chip("SCD40", 0x62)]
    [Chip("SCD41", 0x62, "variant=SCD41")]
    [Chip("SCD43", 0x62, "variant=SCD43")]
    public class SCD40 : SensirionNode
    {
        public SCD40(IMachine machine, string variant = "SCD40") : base(machine)
        {
            var name = variant.ToUpperInvariant();
            variantWord = name == "SCD41" ? 0x1440 : name == "SCD43" ? 0x5441 : 0x0440;
            Reset();
        }

        [Measures("ppm", 0, 40000)] public double CO2 { get; set; } = 450;
        [Measures("degC", -10, 60)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 45;

        protected override void PowerOn()
        {
            base.PowerOn();
            correction = 0;
            asleep = withoutCO2 = false;
            values = new int[3];
        }

        protected override void Command(int command, byte[] arguments)
        {
            if(asleep && command != 0x36F6)
            {
                this.Log(LogLevel.Warning, "Command 0x{0:X4} came while the chip was asleep", command);
                Silence();
                return;
            }
            if(IsBusy(command) || Period > 0 && !WhileMeasuring.Contains(command) || variantWord == 0x0440 && SingleShot.Contains(command))
            {
                Unknown(command);
                return;
            }
            switch(command)
            {
            case 0x21B1:
                Begin();
                Continuous(5);
                break;
            case 0x21AC:
                Begin();
                Continuous(30);
                break;
            case 0x3F86:
                StopSampling();
                Busy(0.5);
                break;
            case 0x219D:
            case 0x2196:
                withoutCO2 = command == 0x2196;
                var time = withoutCO2 ? 0.05 : 5;
                Taken();
                Busy(time);
                Single(time);
                break;
            case 0xEC05:
                if(Fresh)
                {
                    AnswerWords(0.001, values);
                }
                else
                {
                    Silence();
                }
                Taken();
                break;
            case 0xE4B8:
                AnswerWords(0.001, Fresh ? 0x8006 : 0x8000);
                break;
            case 0x3682:
                AnswerWords(0.001, Serial);
                break;
            case 0x202F:
                AnswerWords(0.001, variantWord);
                break;
            case 0x3639:
                AnswerWords(10, 0);
                break;
            case 0xE000:
                Setting(command, arguments, 0.001, 1013);
                break;
            case 0x362F:
                if(Words(arguments) is int[] target && target.Length == 1)
                {
                    correction = target[0] - CO2;
                    AnswerWords(0.4, Unsigned(0x8000 + correction, 16));
                }
                break;
            case 0x3615:
                Busy(0.8);
                break;
            case 0x3632:
                Reset();
                Busy(1.2);
                break;
            case 0x3646:
                Busy(0.03);
                break;
            case 0x36E0:
                Silence();
                StopSampling();
                asleep = true;
                break;
            case 0x36F6:
                asleep = false;
                Busy(0.03);
                break;
            default:
                if(!Pairs.TryGetValue(command, out var pair))
                {
                    Unknown(command);
                    break;
                }
                Setting(pair[0], arguments, 0.001, pair[1]);
                break;
            }
        }

        protected override void Sample()
        {
            base.Sample();
            var shift = (Kept(0x241D, OffsetWhenNew)[0] - OffsetWhenNew) * 175.0 / 65535;
            values = new[] { withoutCO2 ? 0 : Unsigned(CO2 + correction, 16), TemperatureWord(Temperature - shift), HumidityWord(Humidity) };
        }

        private void Begin()
        {
            withoutCO2 = false;
            Silence();
            Taken();
        }

        private readonly int variantWord;
        private double correction;
        private bool asleep, withoutCO2;
        private int[] values;

        private const int OffsetWhenNew = 0x05DA;                       // 4 °C * 65535 / 175

        private static readonly int[] WhileMeasuring = { 0xEC05, 0xE4B8, 0x3F86, 0xE000 };
        private static readonly int[] SingleShot = { 0x219D, 0x2196, 0x36E0, 0x36F6, 0x2445, 0x2340, 0x244E, 0x234B };

        // Command: the command that writes the setting, and its value when new.
        private static readonly Dictionary<int, int[]> Pairs = new Dictionary<int, int[]>
        {
            { 0x241D, new[] { 0x241D, OffsetWhenNew } }, { 0x2318, new[] { 0x241D, OffsetWhenNew } },
            { 0x2427, new[] { 0x2427, 0 } }, { 0x2322, new[] { 0x2427, 0 } },
            { 0x2416, new[] { 0x2416, 1 } }, { 0x2313, new[] { 0x2416, 1 } },
            { 0x243A, new[] { 0x243A, 400 } }, { 0x233F, new[] { 0x243A, 400 } },
            { 0x2445, new[] { 0x2445, 44 } }, { 0x2340, new[] { 0x2445, 44 } },
            { 0x244E, new[] { 0x244E, 156 } }, { 0x234B, new[] { 0x244E, 156 } },
        };
    }

    /// <summary>
    /// Sensirion STCC4 CO2 sensor, I2C 0x64 (ADDR low) or 0x65, 400 to 5000 ppm.
    /// <list type="bullet">
    /// <item>0x218B measures every second, 0x3F86 stops (1.2 s), 0x219D measures once (500 ms); 0xEC05 reads CO2,
    /// temperature, humidity and status, once for each measurement. 0x365B gives the product id 0x0901018A and a serial
    /// number.</item>
    /// <item>0x3650 puts it to sleep, the single byte 0x00 wakes it. 0x278C self-test, 0x362F calibration to a known CO2,
    /// 0x29BC conditioning (22 s), 0x3FBC / 0x3F3D testing mode, shown in the status.</item>
    /// </list>
    /// Temperature and humidity come from an SHT4x at the chip's own port; <see cref="Temperature"/> and
    /// <see cref="Humidity"/> are what that one measures. Without it firmware gives them with 0xE000, and from then on gets
    /// those values back. The pressure (0xE016) changes nothing.
    /// </summary>
    [Chip("STCC4", 0x64)]
    public class STCC4 : SensirionNode
    {
        public STCC4(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("ppm", 400, 5000)] public double CO2 { get; set; } = 450;
        [Measures("degC", -40, 85)] public double Temperature { get; set; } = 25;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 45;

        public override void Write(byte[] data)
        {
            foreach(var value in data)
            {
                onlyZero = bytes++ == 0 && value == 0;
            }
            base.Write(data);
        }

        public override void FinishTransmission()
        {
            if(onlyZero && asleep)
            {
                asleep = false;
                Busy(0.005);
            }
            onlyZero = false;
            bytes = 0;
            base.FinishTransmission();
        }

        protected override void PowerOn()
        {
            base.PowerOn();
            correction = 0;
            asleep = testing = onlyZero = false;
            values = new int[4];
        }

        protected override void Command(int command, byte[] arguments)
        {
            if(asleep)
            {
                this.Log(LogLevel.Warning, "Command 0x{0:X4} came while the chip was asleep", command);
                Silence();
                return;
            }
            if(IsBusy(command) || Period > 0 && !WhileMeasuring.Contains(command))
            {
                Unknown(command);
                return;
            }
            switch(command)
            {
            case 0x218B:
                Silence();
                Taken();
                Continuous(1);
                break;
            case 0x3F86:
                StopSampling();
                Busy(1.2);
                break;
            case 0x219D:
                Taken();
                Busy(0.5);
                Single(0.5);
                break;
            case 0xEC05:
                if(Fresh)
                {
                    AnswerWords(0.001, values);
                }
                else
                {
                    Silence();
                }
                Taken();
                break;
            case 0xE000:
                Silence();
                Setting(command, arguments, 0.001, 0x6666, 0x72B0);
                break;
            case 0xE016:
                Silence();
                Setting(command, arguments, 0.001, 0xC5DA);
                break;
            case 0x3650:
                Silence();
                asleep = true;
                break;
            case 0x29BC:
                Busy(22);
                break;
            case 0x3632:
                correction = 0;
                AnswerWords(0.09, 0);
                break;
            case 0x278C:
                AnswerWords(0.36, 0);
                break;
            case 0x3FBC:
            case 0x3F3D:
                Silence();
                testing = command == 0x3FBC;
                break;
            case 0x362F:
                if(Words(arguments) is int[] target && target.Length == 1)
                {
                    correction = target[0] - CO2;
                    AnswerWords(0.09, Unsigned(0x8000 + correction, 16));
                }
                break;
            case 0x365B:
                AnswerWords(0.001, 0x0901, 0x018A, 0x0000, Serial[0], Serial[1], Serial[2]);
                break;
            default:
                Unknown(command);
                break;
            }
        }

        protected override void Sample()
        {
            base.Sample();
            var given = Kept(0xE000, TemperatureWord(Temperature), Unsigned((Humidity + 6) / 125 * 65535, 16));
            values = new[] { Clamp(CO2 + correction, 0, 0x7FFF), given[0], given[1], testing ? 0x0040 : 0 };
        }

        private double correction;
        private bool asleep, testing, onlyZero;
        private int bytes;
        private int[] values;

        private static readonly int[] WhileMeasuring = { 0xEC05, 0x3F86, 0xE000, 0xE016, 0x3FBC, 0x3F3D };
    }

    /// <summary>
    /// Sensirion SEN54 (<c>variant: "SEN54"</c>) and SEN55 air quality nodes, I2C 0x69: particles, humidity, temperature,
    /// VOC index and, in the SEN55, NOx index.
    /// <list type="bullet">
    /// <item>0x0021 measures every second, 0x0037 the same without particles, 0x0104 stops; 0x0202 tells whether there are
    /// new data, 0x03C4 reads the values. What is not known reads 0xFFFF, or 0x7FFF when the number has a sign.</item>
    /// <item>0xD014 product name, 0xD033 serial number, 0xD100 version, 0xD206 status, 0xD304 reset. 0x60B2 temperature
    /// compensation: offset and slope count at once, not after the time constant.</item>
    /// </list>
    /// The indices are set as they are sent: the algorithm that makes them, with its learning time, is not modelled, nor is
    /// the number of particles (0x0413) or the raw signals of the gas sensor (0x03D2), which read as unknown. The other
    /// settings are kept but change nothing.
    /// </summary>
    [Chip("SEN55", 0x69)]
    [Chip("SEN54", 0x69, "variant=SEN54")]
    public class SEN55 : SensirionNode
    {
        public SEN55(IMachine machine, string variant = "SEN55") : base(machine)
        {
            name = variant.ToUpperInvariant();
            Reset();
        }

        [Measures("ug/m3", 0, 1000)] public double PM1 { get; set; } = 4;
        [Measures("ug/m3", 0, 1000)] public double PM25 { get; set; } = 6;
        [Measures("ug/m3", 0, 1000)] public double PM4 { get; set; } = 7;
        [Measures("ug/m3", 0, 1000)] public double PM10 { get; set; } = 8;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 45;
        [Measures("degC", -10, 50)] public double Temperature { get; set; } = 25;
        [Measures("index", 1, 500)] public double VocIndex { get; set; } = 100;
        [Measures("index", 1, 500)] public double NoxIndex { get; set; } = 1;

        protected override void PowerOn()
        {
            base.PowerOn();
            Forget();
        }

        protected override void Command(int command, byte[] arguments)
        {
            switch(command)
            {
            case 0x0021:
            case 0x0037:
                Silence();
                particles = command == 0x0021;
                Continuous(1);
                break;
            case 0x0104:
                Silence();
                StopSampling();
                Taken();
                Forget();
                break;
            case 0x0202:
                AnswerWords(Delay, Fresh ? 1 : 0);
                break;
            case 0x03C4:
                AnswerWords(Delay, values);
                Taken();
                break;
            case 0x03D2:
                AnswerWords(Delay, values[4], values[5], 0xFFFF, 0xFFFF);
                break;
            case 0x0413:
                AnswerWords(Delay, values[0], values[1], values[2], values[3], 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF);
                break;
            case 0x60B2:
                Setting(command, arguments, Delay, 0, 0, 0);
                break;
            case 0x60C6:
            case 0x60F7:
                Setting(command, arguments, Delay, 0);
                break;
            case 0x60D0:
                Setting(command, arguments, Delay, 100, 12, 12, 180, 50, 230);
                break;
            case 0x60E1:
                Setting(command, arguments, Delay, 1, 12, 12, 720, 50, 230);
                break;
            case 0x6181:
                Setting(command, arguments, Delay, 0, 0, 0, 0);
                break;
            case 0x8004:
                Setting(command, arguments, Delay, 604800 >> 16, 604800 & 0xFFFF);
                break;
            case 0x5607:
            case 0xD210:
                Silence();
                break;
            case 0xD014:
                AnswerText(Delay, name, 32);
                break;
            case 0xD033:
                AnswerText(Delay, "0184EB5D2C1A3F70", 32);
                break;
            case 0xD100:
                AnswerWords(Delay, 0x0200, 0x0004, 0x0001, 0x0000);
                break;
            case 0xD206:
                AnswerWords(Delay, 0, 0);
                break;
            case 0xD304:
                Reset();
                break;
            default:
                Unknown(command);
                break;
            }
        }

        protected override void Sample()
        {
            base.Sample();
            var compensation = Kept(0x60B2, 0, 0, 0);
            var temperature = Temperature * (1 + (short)compensation[1] / 10000.0) + (short)compensation[0] / 200.0;
            Forget();
            if(particles)
            {
                values[0] = Unsigned(PM1 * 10, 16);
                values[1] = Unsigned(PM25 * 10, 16);
                values[2] = Unsigned(PM4 * 10, 16);
                values[3] = Unsigned(PM10 * 10, 16);
            }
            values[4] = Signed(Humidity * 100, 16);
            values[5] = Signed(temperature * 200, 16);
            values[6] = Signed(VocIndex * 10, 16);
            if(name != "SEN54")
            {
                values[7] = Signed(NoxIndex * 10, 16);
            }
        }

        private void Forget()
        {
            values = new[] { 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF };
        }

        private readonly string name;
        private bool particles;
        private int[] values;

        private const double Delay = 0.010;
    }

    /// <summary>
    /// Sensirion SEN66 air quality node, I2C 0x6B: particles, humidity, temperature, VOC and NOx index, and CO2.
    /// <list type="bullet">
    /// <item>0x0021 measures every second, 0x0104 stops and keeps it busy for 1.4 s; 0x0202 tells whether there are new data,
    /// 0x0300 reads the values. What is not known reads 0xFFFF, or 0x7FFF when the number has a sign.</item>
    /// <item>0xD014 product name, 0xD033 serial number, 0xD100 version, 0xD206 status, 0xD304 reset (1.2 s). 0x6707
    /// calibrates to a known CO2.</item>
    /// </list>
    /// All values are there with the first measurement; the real one needs longer for the gases. The indices are set as
    /// they are sent. The number of particles (0x0316) and the raw gas signals (0x0405) read as unknown. The settings are
    /// kept but change nothing.
    /// </summary>
    [Chip("SEN66", 0x6B)]
    public class SEN66 : SensirionNode
    {
        public SEN66(IMachine machine) : base(machine)
        {
            Reset();
        }

        [Measures("ug/m3", 0, 1000)] public double PM1 { get; set; } = 4;
        [Measures("ug/m3", 0, 1000)] public double PM25 { get; set; } = 6;
        [Measures("ug/m3", 0, 1000)] public double PM4 { get; set; } = 7;
        [Measures("ug/m3", 0, 1000)] public double PM10 { get; set; } = 8;
        [Measures("%", 0, 100)] public double Humidity { get; set; } = 45;
        [Measures("degC", -10, 50)] public double Temperature { get; set; } = 25;
        [Measures("index", 1, 500)] public double VocIndex { get; set; } = 100;
        [Measures("index", 1, 500)] public double NoxIndex { get; set; } = 1;
        [Measures("ppm", 0, 40000)] public double CO2 { get; set; } = 450;

        protected override void PowerOn()
        {
            base.PowerOn();
            correction = 0;
            Forget();
        }

        protected override void Command(int command, byte[] arguments)
        {
            if(IsBusy(command))
            {
                return;
            }
            switch(command)
            {
            case 0x0021:
                Silence();
                Continuous(1);
                break;
            case 0x0104:
                StopSampling();
                Taken();
                Forget();
                Busy(1.4);
                break;
            case 0x0202:
                AnswerWords(Delay, Fresh ? 1 : 0);
                break;
            case 0x0300:
                AnswerWords(Delay, values);
                Taken();
                break;
            case 0x0316:
                AnswerWords(Delay, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF);
                break;
            case 0x0405:
                AnswerWords(Delay, values[4], values[5], 0xFFFF, 0xFFFF, values[8]);
                break;
            case 0x6707:
                if(Period <= 0 && Words(arguments) is int[] target && target.Length == 1)
                {
                    correction = target[0] - CO2;
                    AnswerWords(0.5, Unsigned(0x8000 + correction, 16));
                }
                break;
            case 0x6754:
                correction = 0;
                Busy(1.4);
                break;
            case 0x6720:
                Setting(command, arguments, Delay, 1013);
                break;
            case 0x6736:
                Setting(command, arguments, Delay, 0);
                break;
            case 0x6711:
                Setting(command, arguments, Delay, 1);
                break;
            case 0x60B2:
            case 0x6100:
                Setting(command, arguments, Delay, 0, 0, 0, 0);
                break;
            case 0x60D0:
                Setting(command, arguments, Delay, 100, 12, 12, 180, 50, 230);
                break;
            case 0x60E1:
                Setting(command, arguments, Delay, 1, 12, 12, 720, 50, 230);
                break;
            case 0x6181:
                Setting(command, arguments, Delay, 0, 0, 0, 0);
                break;
            case 0x5607:
                Silence();
                break;
            case 0xD014:
                AnswerText(Delay, "SEN66", 32);
                break;
            case 0xD033:
                AnswerText(Delay, "0184EB5D2C1A3F71", 32);
                break;
            case 0xD100:
                AnswerWords(Delay, 0x0400);
                break;
            case 0xD206:
            case 0xD210:
                AnswerWords(Delay, 0, 0);
                break;
            case 0xD304:
                Reset();
                Busy(1.2);
                break;
            default:
                Unknown(command);
                break;
            }
        }

        protected override void Sample()
        {
            base.Sample();
            values = new[]
            {
                Unsigned(PM1 * 10, 16), Unsigned(PM25 * 10, 16), Unsigned(PM4 * 10, 16), Unsigned(PM10 * 10, 16),
                Signed(Humidity * 100, 16), Signed(Temperature * 200, 16), Signed(VocIndex * 10, 16), Signed(NoxIndex * 10, 16),
                Unsigned(CO2 + correction, 16)
            };
        }

        private void Forget()
        {
            values = new[] { 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0xFFFF };
        }

        private double correction;
        private int[] values;

        private const double Delay = 0.010;
    }
}
