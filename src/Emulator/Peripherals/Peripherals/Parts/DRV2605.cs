//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.RegularExpressions;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TI DRV2605L haptic driver for ERM and LRA motors (I2C 0x5A; <c>chip: "DRV2605"</c> for the older part, DEVICE_ID 3).
    /// From the data sheet SLOS854D:
    /// <list type="bullet">
    /// <item>Registers 0x00-0x22 with the reset values of the register map (Table 3); the first written byte is the
    /// register address, further bytes go to the following registers, reads continue from the address too.
    /// STATUS (0x00) is read-only: DEVICE_ID, DIAG_RESULT / OVER_TEMP / OC_DETECT clear on read.</item>
    /// <item>MODE (0x01): DEV_RESET (resets every register, self-clears), STANDBY (default 1; setting it stops playback at
    /// once; GO is ignored in standby), MODE[2:0]: 0 internal trigger, 1 external edge trigger, 2 external level
    /// trigger, 3 PWM / analog input (N_PWM_ANALOG, 0x1D bit 1), 4 audio-to-vibe, 5 real-time playback, 6 diagnostics,
    /// 7 auto-calibration.</item>
    /// <item>GO (0x0C): plays the waveform sequencer 0x04-0x0B (effect IDs 1-123 of the library LIBRARY_SEL, 0x03;
    /// WAIT bit = pause of 10 ms x value; stops at an ID 0 or after slot 8) and self-clears when it ends; clearing it
    /// cancels. In modes 6/7 it runs the diagnostic / auto-calibration and self-clears when done. IN/TRIG (GPIO
    /// input 0): edge mode - a rising edge sets GO, another rising edge while GO is set cancels; level mode - GO
    /// follows the pin.</item>
    /// <item>Continuous modes drive the motor while not in standby: RTP (RTP_INPUT 0x02, signed or unsigned by
    /// DATA_FORMAT_RTP), PWM (duty of IN/TRIG, measured from its edges) or analog input (<see cref="InputVoltage"/>,
    /// 1.8 V = 100%), with the NG_THRESH noise gate; audio-to-vibe (<see cref="AudioInputVpp"/>, ATH_MIN/MAX_INPUT and
    /// ATH_MIN/MAX_DRIVE at 1.8 V / 255 and 100% / 255 per step).</item>
    /// <item>Auto-calibration takes the AUTO_CAL_TIME minimum (150/250/500/1000 ms) and writes A_CAL_COMP (0x18),
    /// A_CAL_BEMF (0x19) and BEMF_GAIN (0x1A bits 1-0) from the motor's <see cref="CalibrationComp"/>,
    /// <see cref="CalibrationBemf"/>, <see cref="CalibrationBemfGain"/>; DIAG_RESULT = 1 when no actuator is
    /// connected (<see cref="ActuatorConnected"/>). OTP_PROGRAM stores 0x16-0x1A for later resets and sets OTP_STATUS.
    /// VBAT (0x21) = VDD x 255 / 5.6 V and, for an LRA, LRA_PERIOD (0x22) = period / 98.46 us while driving.</item>
    /// </list>
    /// What the motor does: <see cref="Playing"/>, <see cref="CurrentEffect"/>, <see cref="CurrentEffectName"/>,
    /// <see cref="Strength"/> (-1..1, negative = braking drive in signed RTP), <see cref="OutputVoltage"/> (full scale
    /// from OD_CLAMP x 21.59 mV in ERM open loop, RATED_VOLTAGE x 21.18 mV in ERM closed loop, OD_CLAMP x 21.22 mV peak
    /// for an LRA), <see cref="PlayedEffects"/>, <see cref="EffectsPlayed"/> / <see cref="EffectsCompleted"/>.
    /// Not from a source (assumptions): the library effect durations - the data sheet lists only names and strengths -
    /// are estimates from the names (clicks/ticks 60 ms - one figure reported on TI's forum for a strong click -, the
    /// 750/1000 ms alerts as named, others by kind, see <see cref="EffectDuration"/>; PLAYBACK_INTERVAL = 1 ms plays
    /// them 5 times faster); an effect's strength is the percentage in its name (the larger one for ramps), constant
    /// while it plays; library 0 ("empty") plays silence for the same time; the time offset registers 0x0D-0x10,
    /// the audio filter / peak time and the closed-loop dynamics are stored but have no effect; the diagnostic takes
    /// <see cref="DiagnosticTime"/> (100 ms); writing GO = 1 while a sequence plays does not restart it; entering a
    /// continuous mode cancels a sequence; the EN pin is always high.
    /// </summary>
    public class DRV2605 : II2CPeripheral, IGPIOReceiver
    {
        public DRV2605(IMachine machine, string chip = "DRV2605L", double vdd = 5.0)
        {
            this.machine = machine;
            Chip = chip.ToUpperInvariant();
            if(Chip != "DRV2605L" && Chip != "DRV2605")
            {
                throw new Exceptions.ConstructionException($"unknown chip {chip}: DRV2605L or DRV2605");
            }
            Vdd = vdd;
            Reset();
        }

        public string Chip { get; }

        public double Vdd { get; set; }

        /// <summary>The motor answers the diagnostic and the calibration (false: open / no actuator).</summary>
        public bool ActuatorConnected { get; set; } = true;

        /// <summary>A_CAL_COMP the calibration of this motor yields (default: the reset value).</summary>
        public int CalibrationComp { get; set; } = 0x0C;

        /// <summary>A_CAL_BEMF the calibration of this motor yields (default: the reset value).</summary>
        public int CalibrationBemf { get; set; } = 0x6C;

        /// <summary>BEMF_GAIN the calibration of this motor yields (default: the reset value 2).</summary>
        public int CalibrationBemfGain { get; set; } = 2;

        /// <summary>Resonance of the LRA in Hz (reported in LRA_PERIOD; assumed 175 Hz, a common LRA).</summary>
        public double LraResonanceHz { get; set; } = 175;

        /// <summary>Seconds a diagnostic run takes (not given by the data sheet).</summary>
        public double DiagnosticTime { get; set; } = 0.1;

        /// <summary>Multiplies the estimated effect durations.</summary>
        public double EffectDurationScale { get; set; } = 1.0;

        /// <summary>Analog input mode: the voltage at IN/TRIG (1.8 V = 100%).</summary>
        public double InputVoltage
        {
            get => inputVoltage;
            set
            {
                inputVoltage = value;
                Evaluate();
            }
        }

        /// <summary>Audio-to-vibe mode: the peak-to-peak audio level at IN/TRIG in volts.</summary>
        public double AudioInputVpp
        {
            get => audioVpp;
            set
            {
                audioVpp = value;
                Evaluate();
            }
        }

        public int Mode => regs[0x01] & 7;

        public string ModeName => ModeNames[Mode];

        public bool Standby => (regs[0x01] & 0x40) != 0;

        public int Library => regs[0x03] & 7;

        public bool GoBit => (regs[0x0C] & 1) != 0;

        public bool Lra => (regs[0x1A] & 0x80) != 0;

        public string MotorType => Lra ? "LRA" : "ERM";

        /// <summary>A waveform sequence, diagnostic or calibration is running.</summary>
        public bool Playing => process != Process.None;

        public string Activity => Standby ? "standby" : process == Process.Sequence ? (currentEffect > 0 ? "effect " + currentEffect : "wait")
            : process == Process.Diagnostics ? "diagnostics" : process == Process.Calibration ? "auto-calibration"
            : Strength != 0 ? ModeName : "idle";

        /// <summary>The library effect playing now (0 = none or a wait).</summary>
        public int CurrentEffect => currentEffect;

        public string CurrentEffectName => EffectName(currentEffect);

        /// <summary>Drive strength now, -1..1 (fraction of full scale).</summary>
        public double Strength { get; private set; }

        public double MaxStrength { get; private set; }

        /// <summary>Drive voltage now (Strength x the full-scale voltage of the motor type and loop).</summary>
        public double OutputVoltage => Strength * FullScaleVoltage;

        public double FullScaleVoltage
        {
            get
            {
                if(Lra)
                {
                    return 21.22e-3 * regs[0x17];
                }
                var openLoop = (regs[0x1D] & 0x20) != 0;
                return openLoop ? 21.59e-3 * regs[0x17] : 21.18e-3 * regs[0x16];
            }
        }

        /// <summary>Effects started since reset.</summary>
        public int EffectsPlayed { get; private set; }

        /// <summary>Sequences that ran to their end (GO self-cleared).</summary>
        public int EffectsCompleted { get; private set; }

        public int SequencesCancelled { get; private set; }

        public int Calibrations { get; private set; }

        public int Diagnostics { get; private set; }

        /// <summary>The last (up to) 32 effect IDs started, oldest first.</summary>
        public string PlayedEffects => string.Join(",", played);

        /// <summary>The last (up to) 32 RTP_INPUT values written in RTP mode, oldest first.</summary>
        public string RtpHistory => string.Join(",", rtpHistory);

        /// <summary>The register value at <paramref name="address"/> (without read side effects).</summary>
        public int RegisterValue(int address) => address >= 0 && address < regs.Length ? regs[address] : -1;

        /// <summary>The name of library effect <paramref name="id"/> (data sheet 12.1.2).</summary>
        public static string EffectName(int id) => id >= 1 && id <= EffectNames.Length ? EffectNames[id - 1] : "";

        /// <summary>Estimated duration of effect <paramref name="id"/> in seconds at the 5 ms playback interval.</summary>
        public static double EffectDuration(int id)
        {
            var n = EffectName(id);
            if(n == "")
            {
                return 0;
            }
            var ms = Regex.Match(n, @"^(\d+) ms Alert");
            if(ms.Success)
            {
                return int.Parse(ms.Groups[1].Value) / 1000.0;
            }
            if(n.StartsWith("Long buzz"))
            {
                return 5.0;
            }
            if(n.Contains("Ramp"))
            {
                return n.Contains("Long") ? 0.5 : n.Contains("Medium") ? 0.3 : 0.15;
            }
            if(n.StartsWith("Triple"))
            {
                return 0.18;
            }
            if(n.Contains("Double"))
            {
                return n.StartsWith("Long") ? 0.25 : 0.12;
            }
            if(n.Contains("Click") || n.Contains("Tick"))
            {
                return 0.06;
            }
            if(n.Contains("Bump"))
            {
                return 0.08;
            }
            return n.Contains("Fuzz") ? 0.15 : 0.3;    // buzz, pulsing, hum
        }

        /// <summary>Strength of effect <paramref name="id"/>: the (largest) percentage in its name.</summary>
        public static double EffectStrength(int id)
        {
            var p = Regex.Matches(EffectName(id), @"(\d+)\s*%|(\d+) to (\d+)\s*%");
            var best = 0.0;
            foreach(Match m in Regex.Matches(EffectName(id), @"(\d+)(?=\s*(?:%| to \d+\s*%))"))
            {
                best = Math.Max(best, int.Parse(m.Groups[1].Value));
            }
            return best / 100.0;
        }

        public void Reset()
        {
            generation++;
            Array.Copy(Defaults, regs, regs.Length);
            regs[0x00] = (byte)((Chip == "DRV2605L" ? 7 : 3) << 5);
            if(otpProgrammed)
            {
                Array.Copy(otp, 0, regs, 0x16, 5);
                regs[0x1E] |= 0x04;
            }
            pointer = 0;
            process = Process.None;
            currentEffect = 0;
            Strength = 0;
            MaxStrength = 0;
            EffectsPlayed = EffectsCompleted = SequencesCancelled = Calibrations = Diagnostics = 0;
            played.Clear();
            rtpHistory.Clear();
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            pointer = data[0];
            for(var i = 1; i < data.Length; i++)
            {
                WriteRegister(pointer, data[i]);
                pointer++;
            }
        }

        public byte[] Read(int count = 1)
        {
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = pointer < regs.Length ? regs[pointer] : (byte)0;
                if(pointer == 0x00)
                {
                    regs[0x00] &= 0xF4;     // DIAG_RESULT, OVER_TEMP, OC_DETECT clear on read
                }
                pointer++;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        /// <summary>IN/TRIG (GPIO input 0): trigger in modes 1/2, PWM input in mode 3.</summary>
        public void OnGPIO(int number, bool value)
        {
            if(number != 0 || value == trigLevel)
            {
                return;
            }
            trigLevel = value;
            var now = PartTime.Now(machine);
            if(value)
            {
                if(lastRise >= 0 && lastFall > lastRise)
                {
                    var period = now - lastRise;
                    if(period > 0)
                    {
                        pwmDuty = (lastFall - lastRise) / period;
                    }
                }
                lastRise = now;
            }
            else
            {
                lastFall = now;
            }
            if(Standby)
            {
                return;
            }
            if(Mode == 1 && value)
            {
                if(process == Process.Sequence)
                {
                    Cancel();
                }
                else
                {
                    StartSequence();
                }
            }
            else if(Mode == 2)
            {
                if(value && process == Process.None)
                {
                    StartSequence();
                }
                else if(!value && process == Process.Sequence)
                {
                    Cancel();
                }
            }
            else if(Mode == 3)
            {
                Evaluate();
            }
        }

        /// <summary>Set the PWM duty seen at IN/TRIG directly (0..1), instead of driving the pin.</summary>
        public void SetPwmDuty(double duty)
        {
            pwmDuty = Math.Max(0, Math.Min(1, duty));
            Evaluate();
        }

        private void WriteRegister(byte reg, byte value)
        {
            if(reg >= regs.Length)
            {
                return;
            }
            switch(reg)
            {
            case 0x00:
                return;     // read-only
            case 0x01:
                if((value & 0x80) != 0)
                {
                    Reset();
                    return;
                }
                regs[0x01] = (byte)(value & 0x47);
                if(Standby)
                {
                    if(process != Process.None)
                    {
                        Cancel();
                    }
                }
                else if(process == Process.Sequence && (Mode >= 3 && Mode <= 5))
                {
                    Cancel();
                }
                break;
            case 0x02:
                regs[0x02] = value;
                if(Mode == 5 && !Standby)
                {
                    rtpHistory.Enqueue(value);
                    while(rtpHistory.Count > 32)
                    {
                        rtpHistory.Dequeue();
                    }
                }
                break;
            case 0x0C:
            {
                var go = (value & 1) != 0;
                if(go && !GoBit)
                {
                    Fire();
                }
                else if(!go && GoBit)
                {
                    Cancel();
                }
                return;
            }
            case 0x1E:
                regs[0x1E] = (byte)((regs[0x1E] & 0x04) | (value & 0xF1));
                if((value & 0x01) != 0 && !otpProgrammed)
                {
                    otpProgrammed = true;
                    Array.Copy(regs, 0x16, otp, 0, 5);
                    regs[0x1E] = (byte)((regs[0x1E] & ~0x01) | 0x04);
                }
                break;
            default:
                regs[reg] = value;
                break;
            }
            Evaluate();
        }

        private void Fire()
        {
            if(Standby)
            {
                this.Log(LogLevel.Debug, "GO ignored in standby");
                return;
            }
            switch(Mode)
            {
            case 0: case 1: case 2:
                StartSequence();
                break;
            case 6:
                StartTimed(Process.Diagnostics, DiagnosticTime, () =>
                {
                    Diagnostics++;
                    SetDiag(!ActuatorConnected);
                });
                break;
            case 7:
            {
                var t = new[] { 0.15, 0.25, 0.5, 1.0 }[(regs[0x1E] >> 4) & 3];
                StartTimed(Process.Calibration, t, () =>
                {
                    Calibrations++;
                    if(ActuatorConnected)
                    {
                        regs[0x18] = (byte)CalibrationComp;
                        regs[0x19] = (byte)CalibrationBemf;
                        regs[0x1A] = (byte)((regs[0x1A] & ~3) | (CalibrationBemfGain & 3));
                    }
                    SetDiag(!ActuatorConnected);
                });
                break;
            }
            default:
                // continuous modes: the GO signal comes from the mode itself, the GO bit is just stored
                regs[0x0C] |= 1;
                break;
            }
        }

        private void SetDiag(bool fail)
        {
            regs[0x00] = (byte)((regs[0x00] & ~0x08) | (fail ? 0x08 : 0));
        }

        private void StartTimed(Process p, double seconds, Action done)
        {
            var g = ++generation;
            process = p;
            regs[0x0C] |= 1;
            Strength = 0;
            PartTime.After(machine, seconds, () =>
            {
                if(g != generation)
                {
                    return;
                }
                done();
                process = Process.None;
                regs[0x0C] &= 0xFE;
                Evaluate();
            });
        }

        private void StartSequence()
        {
            var g = ++generation;
            process = Process.Sequence;
            regs[0x0C] |= 1;
            var slot = 0;
            Action step = null;
            step = () =>
            {
                if(g != generation)
                {
                    return;
                }
                var v = slot < 8 ? regs[0x04 + slot] : 0;
                slot++;
                if(v == 0)
                {
                    // end of the sequence: GO self-clears
                    EffectsCompleted++;
                    process = Process.None;
                    currentEffect = 0;
                    regs[0x0C] &= 0xFE;
                    Evaluate();
                    return;
                }
                var interval = (regs[0x1F] & 0x10) != 0 ? 0.2 : 1.0;
                double t;
                if((v & 0x80) != 0)
                {
                    currentEffect = 0;
                    Strength = 0;
                    t = (v & 0x7F) * 0.010;
                }
                else
                {
                    var id = v & 0x7F;
                    currentEffect = id;
                    EffectsPlayed++;
                    played.Enqueue(id);
                    while(played.Count > 32)
                    {
                        played.Dequeue();
                    }
                    Strength = Library == 0 ? 0 : EffectStrength(id);
                    MaxStrength = Math.Max(MaxStrength, Math.Abs(Strength));
                    t = EffectDuration(id) * interval * EffectDurationScale;
                    UpdateMonitors();
                }
                PartTime.After(machine, Math.Max(t, 1e-6), step);
            };
            step();
        }

        private void Cancel()
        {
            generation++;
            if(process == Process.Sequence)
            {
                SequencesCancelled++;
            }
            process = Process.None;
            currentEffect = 0;
            regs[0x0C] &= 0xFE;
            Evaluate();
        }

        // the drive of the continuous modes (and zero when nothing plays)
        private void Evaluate()
        {
            if(process != Process.None)
            {
                return;
            }
            double s = 0;
            if(!Standby)
            {
                switch(Mode)
                {
                case 3:
                {
                    var analog = (regs[0x1D] & 0x02) != 0;
                    s = analog ? Math.Max(0, Math.Min(1, inputVoltage / 1.8)) : pwmDuty;
                    var gate = new[] { 0, 0.02, 0.04, 0.08 }[(regs[0x1D] >> 6) & 3];
                    if(s < gate)
                    {
                        s = 0;
                    }
                    break;
                }
                case 4:
                {
                    var min = regs[0x12] * 1.8 / 255;
                    var max = regs[0x13] * 1.8 / 255;
                    if(audioVpp >= min && max > min)
                    {
                        var x = Math.Min(1, (audioVpp - min) / (max - min));
                        s = (regs[0x14] + x * (regs[0x15] - regs[0x14])) / 255.0;
                    }
                    break;
                }
                case 5:
                {
                    var v = regs[0x02];
                    s = (regs[0x1D] & 0x08) != 0 ? v / 255.0 : (sbyte)v / 127.0;
                    break;
                }
                }
            }
            Strength = s;
            MaxStrength = Math.Max(MaxStrength, Math.Abs(s));
            UpdateMonitors();
        }

        private void UpdateMonitors()
        {
            if(Strength == 0)
            {
                return;
            }
            regs[0x21] = (byte)Math.Min(255, Math.Round(Vdd * 255 / 5.6));
            if(Lra && LraResonanceHz > 0)
            {
                regs[0x22] = (byte)Math.Min(255, Math.Round(1e6 / LraResonanceHz / 98.46));
            }
        }

        private enum Process { None, Sequence, Diagnostics, Calibration }

        private static readonly string[] ModeNames =
            { "internal trigger", "external trigger (edge)", "external trigger (level)", "PWM/analog input", "audio-to-vibe",
              "real-time playback", "diagnostics", "auto-calibration" };

        // register map reset values (data sheet Table 3)
        private static readonly byte[] Defaults =
        {
            0xE0, 0x40, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x05, 0x19, 0xFF, 0x19, 0xFF, 0x3E, 0x8C, 0x0C, 0x6C, 0x36, 0x93, 0xF5, 0xA0, 0x20, 0x80,
            0x33, 0x00, 0x00
        };

        // data sheet 12.1.2, Waveform Library Effects List (IDs 1-123)
        private static readonly string[] EffectNames =
        {
            "Strong Click - 100%",
            "Strong Click - 60%",
            "Strong Click - 30%",
            "Sharp Click - 100%",
            "Sharp Click - 60%",
            "Sharp Click - 30%",
            "Soft Bump - 100%",
            "Soft Bump - 60%",
            "Soft Bump - 30%",
            "Double Click - 100%",
            "Double Click - 60%",
            "Triple Click - 100%",
            "Soft Fuzz - 60%",
            "Strong Buzz - 100%",
            "750 ms Alert 100%",
            "1000 ms Alert 100%",
            "Strong Click 1 - 100%",
            "Strong Click 2 - 80%",
            "Strong Click 3 - 60%",
            "Strong Click 4 - 30%",
            "Medium Click 1 - 100%",
            "Medium Click 2 - 80%",
            "Medium Click 3 - 60%",
            "Sharp Tick 1 - 100%",
            "Sharp Tick 2 - 80%",
            "Sharp Tick 3 - 60%",
            "Short Double Click Strong 1 - 100%",
            "Short Double Click Strong 2 - 80%",
            "Short Double Click Strong 3 - 60%",
            "Short Double Click Strong 4 - 30%",
            "Short Double Click Medium 1 - 100%",
            "Short Double Click Medium 2 - 80%",
            "Short Double Click Medium 3 - 60%",
            "Short Double Sharp Tick 1 - 100%",
            "Short Double Sharp Tick 2 - 80%",
            "Short Double Sharp Tick 3 - 60%",
            "Long Double Sharp Click Strong 1 - 100%",
            "Long Double Sharp Click Strong 2 - 80%",
            "Long Double Sharp Click Strong 3 - 60%",
            "Long Double Sharp Click Strong 4 - 30%",
            "Long Double Sharp Click Medium 1 - 100%",
            "Long Double Sharp Click Medium 2 - 80%",
            "Long Double Sharp Click Medium 3 - 60%",
            "Long Double Sharp Tick 1 - 100%",
            "Long Double Sharp Tick 2 - 80%",
            "Long Double Sharp Tick 3 - 60%",
            "Buzz 1 - 100%",
            "Buzz 2 - 80%",
            "Buzz 3 - 60%",
            "Buzz 4 - 40%",
            "Buzz 5 - 20%",
            "Pulsing Strong 1 - 100%",
            "Pulsing Strong 2 - 60%",
            "Pulsing Medium 1 - 100%",
            "Pulsing Medium 2 - 60%",
            "Pulsing Sharp 1 - 100%",
            "Pulsing Sharp 2 - 60%",
            "Transition Click 1 - 100%",
            "Transition Click 2 - 80%",
            "Transition Click 3 - 60%",
            "Transition Click 4 - 40%",
            "Transition Click 5 - 20%",
            "Transition Click 6 - 10%",
            "Transition Hum 1 - 100%",
            "Transition Hum 2 - 80%",
            "Transition Hum 3 - 60%",
            "Transition Hum 4 - 40%",
            "Transition Hum 5 - 20%",
            "Transition Hum 6 - 10%",
            "Transition Ramp Down Long Smooth 1 - 100 to 0%",
            "Transition Ramp Down Long Smooth 2 - 100 to 0%",
            "Transition Ramp Down Medium Smooth 1 - 100 to 0%",
            "Transition Ramp Down Medium Smooth 2 - 100 to 0%",
            "Transition Ramp Down Short Smooth 1 - 100 to 0%",
            "Transition Ramp Down Short Smooth 2 - 100 to 0%",
            "Transition Ramp Down Long Sharp 1 - 100 to 0%",
            "Transition Ramp Down Long Sharp 2 - 100 to 0%",
            "Transition Ramp Down Medium Sharp 1 - 100 to 0%",
            "Transition Ramp Down Medium Sharp 2 - 100 to 0%",
            "Transition Ramp Down Short Sharp 1 - 100 to 0%",
            "Transition Ramp Down Short Sharp 2 - 100 to 0%",
            "Transition Ramp Up Long Smooth 1 - 0 to 100%",
            "Transition Ramp Up Long Smooth 2 - 0 to 100%",
            "Transition Ramp Up Medium Smooth 1 - 0 to 100%",
            "Transition Ramp Up Medium Smooth 2 - 0 to 100%",
            "Transition Ramp Up Short Smooth 1 - 0 to 100%",
            "Transition Ramp Up Short Smooth 2 - 0 to 100%",
            "Transition Ramp Up Long Sharp 1 - 0 to 100%",
            "Transition Ramp Up Long Sharp 2 - 0 to 100%",
            "Transition Ramp Up Medium Sharp 1 - 0 to 100%",
            "Transition Ramp Up Medium Sharp 2 - 0 to 100%",
            "Transition Ramp Up Short Sharp 1 - 0 to 100%",
            "Transition Ramp Up Short Sharp 2 - 0 to 100%",
            "Transition Ramp Down Long Smooth 1 - 50 to 0%",
            "Transition Ramp Down Long Smooth 2 - 50 to 0%",
            "Transition Ramp Down Medium Smooth 1 - 50 to 0%",
            "Transition Ramp Down Medium Smooth 2 - 50 to 0%",
            "Transition Ramp Down Short Smooth 1 - 50 to 0%",
            "Transition Ramp Down Short Smooth 2 - 50 to 0%",
            "Transition Ramp Down Long Sharp 1 - 50 to 0%",
            "Transition Ramp Down Long Sharp 2 - 50 to 0%",
            "Transition Ramp Down Medium Sharp 1 - 50 to 0%",
            "Transition Ramp Down Medium Sharp 2 - 50 to 0%",
            "Transition Ramp Down Short Sharp 1 - 50 to 0%",
            "Transition Ramp Down Short Sharp 2 - 50 to 0%",
            "Transition Ramp Up Long Smooth 1 - 0 to 50%",
            "Transition Ramp Up Long Smooth 2 - 0 to 50%",
            "Transition Ramp Up Medium Smooth 1 - 0 to 50%",
            "Transition Ramp Up Medium Smooth 2 - 0 to 50%",
            "Transition Ramp Up Short Smooth 1 - 0 to 50%",
            "Transition Ramp Up Short Smooth 2 - 0 to 50%",
            "Transition Ramp Up Long Sharp 1 - 0 to 50%",
            "Transition Ramp Up Long Sharp 2 - 0 to 50%",
            "Transition Ramp Up Medium Sharp 1 - 0 to 50%",
            "Transition Ramp Up Medium Sharp 2 - 0 to 50%",
            "Transition Ramp Up Short Sharp 1 - 0 to 50%",
            "Transition Ramp Up Short Sharp 2 - 0 to 50%",
            "Long buzz for programmatic stopping - 100%",
            "Smooth Hum 1 (No kick or brake pulse) - 50%",
            "Smooth Hum 2 (No kick or brake pulse) - 40%",
            "Smooth Hum 3 (No kick or brake pulse) - 30%",
            "Smooth Hum 4 (No kick or brake pulse) - 20%",
            "Smooth Hum 5 (No kick or brake pulse) - 10%"
        };

        private readonly IMachine machine;
        private readonly byte[] regs = new byte[0x23];
        private readonly byte[] otp = new byte[5];
        private readonly Queue<int> played = new Queue<int>();
        private readonly Queue<int> rtpHistory = new Queue<int>();
        private bool otpProgrammed;
        private byte pointer;
        private Process process;
        private int currentEffect;
        private int generation;
        private double inputVoltage;
        private double audioVpp;
        private double pwmDuty;
        private bool trigLevel;
        private double lastRise = -1, lastFall = -1;
    }
}
