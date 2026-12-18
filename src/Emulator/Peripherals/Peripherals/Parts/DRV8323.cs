//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// TI DRV8323S / DRV8323RS three-phase smart gate driver with three current-sense amplifiers, SPI variant (data
    /// sheet SLVSDJ3D, March 2022). Register it on the SPI bus at its nSCS pin; GPIO inputs: 0 INHA, 1 INLA, 2 INHB,
    /// 3 INLB, 4 INHC, 5 INLC, 6 ENABLE. Output <see cref="Fault"/> (nFAULT, open drain: high = released).
    /// <para>SPI (8.5.1): 16-bit words W0 (1 = read) A3..A0 D10..D0, answered in the same word: five don't-care bits
    /// (read as 0 here) and the register's present content - for a write, the content before the write. Frames of
    /// other than 16 clocks are ignored. SPI is off while the device sleeps (SDO read as 0); registers are reset on
    /// power-up, on entering sleep and in UVLO.</para>
    /// <para>Registers (8.6, tables 8-12 to 8-19): 0x00 Fault Status 1 (FAULT, VDS_OCP, GDF, UVLO, OTSD, VDS_HA ..
    /// VDS_LC), 0x01 VGS Status 2 (SA_OC, SB_OC, SC_OC, OTW, CPUV, VGS_xx), 0x02 Driver Control (DIS_CPUV, DIS_GDF,
    /// OTW_REP, PWM_MODE 6:5, 1PWM_COM, 1PWM_DIR, COAST, BRAKE, CLR_FLT; default 0x000), 0x03 Gate Drive HS (LOCK 10:8,
    /// IDRIVEP_HS, IDRIVEN_HS; default 0x3FF), 0x04 Gate Drive LS (CBC, TDRIVE, IDRIVEP_LS, IDRIVEN_LS; default 0x7FF),
    /// 0x05 OCP Control (TRETRY, DEAD_TIME, OCP_MODE, OCP_DEG, VDS_LVL; default 0x159), 0x06 CSA Control (CSA_FET,
    /// VREF_DIV, LS_REF, CSA_GAIN, DIS_SEN, CSA_CAL_A/B/C, SEN_LVL; default 0x283). LOCK: writing 110b locks - further
    /// writes are ignored except to LOCK and to 0x02 bits 2..0; writing 011b unlocks. CLR_FLT clears the latched fault
    /// bits and reverts to 0.</para>
    /// <para>PWM modes (8.3.1.1, tables 8-2 to 8-6): 6x - GH = INH and not INL, GL = INL and not INH; 3x - INL low =
    /// Hi-Z, else INH high = high side, low = low side; 1x - INHA is the PWM, INLA/INHB/INLB the state (hall) inputs,
    /// INHC (OR 1PWM_DIR) the direction, INLC low (OR BRAKE) brakes (all low sides on); the 6-step table 8-4
    /// (synchronous: the PWM phase's low side gets the inverse PWM) or 8-5 (1PWM_COM = 1, asynchronous: it stays off);
    /// independent - GH = INH, GL = INL (both on would short the half-bridge: shown as both off here). COAST puts all
    /// FETs off. IDRIVE, TDRIVE and dead time are not modelled.</para>
    /// <para>Protection (8.3.6, table 8-7): VDS over-current - a conducting FET with I·<c>rdsOn</c> above VDS_LVL
    /// (0.06 to 1.88 V) for OCP_DEG (2/4/6/8 µs); VSENSE over-current - a low side with I·<c>shunt</c> above SEN_LVL
    /// (0.25/0.5/0.75/1 V) unless DIS_SEN. OCP_MODE 00: all FETs off, nFAULT low, latched until CLR_FLT or an ENABLE
    /// reset pulse; 01: the same for tRETRY (4 ms, or 50 µs with TRETRY) and then automatically (with CBC = 1, the
    /// default, also cleared by the next PWM input edge); 10: report only (nFAULT and the bits, until CLR_FLT); 11:
    /// nothing. VM under-voltage below 5.6 V (5.8 V rising): all off, UVLO latched in the register, registers reset.
    /// Thermal (<see cref="DieTemperature"/>): OTW above 150 °C (typical, 20 °C hysteresis), reported on nFAULT with
    /// OTW_REP; OTSD above 170 °C: all off, recovers below 160 °C, the TSD bit stays until a clear. Gate-driver faults
    /// and the charge pump are not modelled.</para>
    /// <para>ENABLE (8.4.1): a low pulse of 8 to 40 µs (tRST) clears faults; the gates follow the inputs for 50 µs after
    /// ENABLE falls, then are off; low for longer than tRST: sleep (registers reset). After ENABLE rises from sleep the
    /// device is ready after tWAKE (1 ms, the data sheet's maximum; no typical value), nFAULT is low meanwhile.</para>
    /// <para>Current-sense amplifiers (8.3.4.1, equation 3; DRV8323 only): SOx = VREF/2 - G·(SPx - SNx) (VREF_DIV = 1,
    /// bidirectional) or VREF - G·(SPx - SNx) (VREF_DIV = 0), with a low-side shunt (<c>shunt</c> Ω) per phase: the
    /// voltage across it is the current from the phase to ground while the low side conducts. CSA_CAL_x shorts the
    /// inputs. G = 5/10/20/40 V/V. SOA/SOB/SOC go to <c>adc</c> channels <c>soAChannel</c>/<c>soBChannel</c>/
    /// <c>soCChannel</c>, clamped to 0..<c>vref</c>.</para>
    /// <para>A <see cref="BldcMotor"/> (constructor <c>motor</c>) is driven by the gates. For tests: <see cref="Gates"/>,
    /// <see cref="Register"/>, <see cref="Mode"/>, <see cref="Events"/>, <see cref="Frames"/>.</para>
    /// </summary>
    public class DRV8323 : ThreePhaseDriver, ISPIPeripheral
    {
        public DRV8323(IMachine machine, BldcMotor motor = null, double vm = 24, IAnalogInputs adc = null, int soAChannel = -1,
            int soBChannel = -1, int soCChannel = -1, double vref = 3.3, double shunt = 0.01, double rdsOn = 0.005,
            bool enable = false)
            : base(machine, motor, vm, 7)
        {
            this.adc = adc;
            soChannel[0] = soAChannel;
            soChannel[1] = soBChannel;
            soChannel[2] = soCChannel;
            Vref = vref;
            Shunt = shunt;
            RdsOn = rdsOn;
            Fault = new GPIO();
            SetPinDefault(6, enable);
            Reset();
            AttachMotor();
        }

        public GPIO Fault { get; }

        public double Vref { get; set; }
        public double Shunt { get; set; }
        public double RdsOn { get; set; }

        public bool Sleeping => sleeping;
        public bool Ready => !sleeping && !waking && !UnderVoltage;
        public bool UnderVoltage => uvlo;
        public bool Locked => ((regs[3] >> 8) & 7) == 6;

        public string Mode => new[] { "6x", "3x", "1x", "independent" }[(regs[2] >> 5) & 3];
        public int CsaGain => new[] { 5, 10, 20, 40 }[(regs[6] >> 6) & 3];
        public double VdsLevel => VdsTable[regs[5] & 15];
        public double SenseLevel => 0.25 * ((regs[6] & 3) + 1);

        public int Frames { get; private set; }
        public int FrameErrors { get; private set; }

        public double SOA => So(0);
        public double SOB => So(1);
        public double SOC => So(2);

        /// <summary>The register at <paramref name="address"/> as the SPI reads it.</summary>
        public int Register(int address)
        {
            Sync();
            return ReadRegister(address);
        }

        public override void Reset()
        {
            base.Reset();
            ResetRegisters();
            fault1 = fault2 = 0;
            uvlo = supplyVolts < UvloFalling;
            sleeping = !pin[6];
            waking = false;
            ocpOff = false;
            outputsFollow = true;
            byteCount = 0;
            word = 0;
            answer = 0;
            Frames = FrameErrors = 0;
            fellAt = double.NegativeInfinity;
            Update();
        }

        public byte Transmit(byte data)
        {
            if(sleeping || waking)
            {
                byteCount++;
                return 0;
            }
            byte result = 0;
            if(byteCount == 0)
            {
                Sync();
                var address = (data >> 3) & 15;     // W0 A3..A0 are the first five bits of the word
                answer = ReadRegister(address) & 0x7FF;
                result = (byte)((answer >> 8) & 7);
            }
            else if(byteCount == 1)
            {
                result = (byte)answer;
            }
            word = (word << 8) | data;
            byteCount++;
            return result;
        }

        public void FinishTransmission()
        {
            var count = byteCount;
            byteCount = 0;
            if(count == 0 || sleeping || waking)
            {
                return;
            }
            if(count != 2)
            {
                FrameErrors++;
                word = 0;
                return;
            }
            Sync();
            Frames++;
            var w = word & 0xFFFF;
            word = 0;
            if((w & 0x8000) != 0)
            {
                return;                             // a read: the answer went out with the word
            }
            Write((w >> 11) & 15, w & 0x7FF);
            Update();
        }

        protected override void OnPin(int number, bool value, bool old)
        {
            if(number < 6)
            {
                if(value != old && ocpOff && retryMode && (regs[4] & 0x400) != 0)
                {
                    ocpOff = false;                 // CBC: a PWM input clears a retrying over-current fault
                    CancelTimer("retry");
                    ClearOcpBits();
                    Log("CBC-CLEAR");
                }
                return;
            }
            if(value == old)
            {
                return;
            }
            var now = Now;
            if(!value)
            {
                fellAt = now;
                StartTimer("follow", FollowTime, () => outputsFollow = false);
                StartTimer("sleep", ResetMax, () =>
                {
                    sleeping = true;
                    ResetRegisters();
                    fault1 = fault2 = 0;
                    ocpOff = false;
                    Log("SLEEP");
                });
                return;
            }
            CancelTimer("follow");
            outputsFollow = true;
            if(sleeping)
            {
                sleeping = false;
                waking = true;
                StartTimer("wake", WakeTime, () =>
                {
                    waking = false;
                    Log("WAKE");
                });
                return;
            }
            CancelTimer("sleep");
            if(now - fellAt >= ResetMin)
            {
                ClearFaults();
                Log("RESET-PULSE");
            }
        }

        protected override void OnSupplyChanged(double old, double now)
        {
            if(!uvlo && now < UvloFalling)
            {
                uvlo = true;
                ResetRegisters();
                fault1 = (fault1 | 0x80) & ~0;
                ocpOff = false;
                Log("UVLO");
            }
            else if(uvlo && now >= UvloRising)
            {
                uvlo = false;
                fault1 |= 0x80;                     // the UVLO bit stays until cleared
            }
        }

        protected override void OnTemperatureChanged()
        {
            otw = temperature > OtwSet || (otw && temperature >= OtwSet - OtwHysteresis);
            if(!otsd && temperature > OtsdSet)
            {
                otsd = true;
                fault1 |= 0x40;
                Log("OTSD");
            }
            else if(otsd && temperature < OtsdSet - OtsdHysteresis)
            {
                otsd = false;
            }
        }

        protected override void ComputeGates(bool[] h, bool[] l)
        {
            var off = sleeping || waking || uvlo || otsd || ocpOff || !outputsFollow || (regs[2] & 4) != 0;
            for(var k = 0; k < 3; k++)
            {
                h[k] = l[k] = false;
            }
            if(off)
            {
                return;
            }
            var mode = (regs[2] >> 5) & 3;
            if(mode == 2)
            {
                OnePwm(h, l);
                return;
            }
            for(var k = 0; k < 3; k++)
            {
                var inh = pin[2 * k];
                var inl = pin[2 * k + 1];
                switch(mode)
                {
                case 0:
                    h[k] = inh && !inl;
                    l[k] = inl && !inh;
                    break;
                case 1:
                    h[k] = inl && inh;
                    l[k] = inl && !inh;
                    break;
                default:
                    h[k] = inh;
                    l[k] = inl;
                    break;
                }
            }
        }

        protected override double OverCurrentLimit(int k, bool highSide)
        {
            var mode = (regs[5] >> 6) & 3;
            if(mode == 3 || !Ready)
            {
                return 0;
            }
            var vds = VdsLevel / RdsOn;
            if(highSide || (regs[6] & 0x20) != 0 || Shunt <= 0)
            {
                return vds;
            }
            return Math.Min(vds, SenseLevel / Shunt);
        }

        protected override double OverCurrentDeglitch => 2e-6 * (((regs[5] >> 4) & 3) + 1);

        protected override void OnOverCurrent(int k, bool highSide)
        {
            var i = Math.Abs(current[k]);
            var vds = i * RdsOn > VdsLevel;
            if(vds)
            {
                fault1 |= 0x200 | (1 << (5 - 2 * k - (highSide ? 0 : 1)));
                Log("VDS-" + (highSide ? "H" : "L") + "ABC"[k]);
            }
            if(!highSide && (regs[6] & 0x20) == 0 && i * Shunt > SenseLevel)
            {
                fault2 |= 1 << (10 - k);
                Log("SEN-" + "ABC"[k]);
            }
            var mode = (regs[5] >> 6) & 3;
            reportOnly = mode == 2;
            if(mode == 0 || mode == 1)
            {
                ocpOff = true;
                retryMode = mode == 1;
                if(retryMode)
                {
                    StartTimer("retry", (regs[5] & 0x400) != 0 ? 50e-6 : 4e-3, () =>
                    {
                        ocpOff = false;
                        ClearOcpBits();
                        Log("RETRY");
                    });
                }
            }
        }

        protected override void UpdateOutputs()
        {
            Fault.Set(!(FaultActive() || waking));
        }

        protected override void PushSense()
        {
            if(adc == null)
            {
                return;
            }
            for(var k = 0; k < 3; k++)
            {
                if(soChannel[k] >= 0)
                {
                    adc.SetVoltage(soChannel[k], SenseVoltage(k));
                }
            }
        }

        private void OnePwm(bool[] h, bool[] l)
        {
            if(!pin[5] || (regs[2] & 2) != 0)
            {
                l[0] = l[1] = l[2] = true;          // brake: all low sides on
                return;
            }
            var pwm = pin[0];
            var code = (pin[1] ? 4 : 0) | (pin[2] ? 2 : 0) | (pin[3] ? 1 : 0);
            var reverse = pin[4] || (regs[2] & 8) != 0;
            if(reverse && code != 0 && code != 7)
            {
                code ^= 7;                          // table 8-4: with INHC = 1 the state inputs are inverted
            }
            var sync = (regs[2] & 16) == 0;
            // (PWM phase, low phase, second low phase or -1), table 8-4 rows by INLA INHB INLB
            int p, lo1, lo2 = -1;
            switch(code)
            {
            case 6: p = 1; lo1 = 2; break;          // state 1: B -> C
            case 4: p = 0; lo1 = 2; break;          // state 2: A -> C
            case 5: p = 0; lo1 = 1; break;          // state 3: A -> B
            case 1: p = 2; lo1 = 1; break;          // state 4: C -> B
            case 3: p = 2; lo1 = 0; break;          // state 5: C -> A
            case 2: p = 1; lo1 = 0; break;          // state 6: B -> A
            case 7: p = 0; lo1 = 1; lo2 = 2; break; // align
            default: return;                        // stop
            }
            h[p] = pwm;
            l[p] = !pwm && sync;
            l[lo1] = true;
            if(lo2 >= 0)
            {
                l[lo2] = true;
            }
        }

        private bool FaultActive()
        {
            var reportOtw = (regs[2] & 0x80) != 0 && otw;
            return uvlo || otsd || ocpOff || (reportOnly && (fault1 & 0x3F) != 0) || reportOtw
                || ((fault1 & 0x200) != 0 && !retryMode && !reportOnly) || (fault2 & 0x700) != 0 && !retryMode;
        }

        private int ReadRegister(int address)
        {
            switch(address)
            {
            case 0:
                var f1 = fault1 & 0x3FF;
                if(uvlo)
                {
                    f1 |= 0x80;
                }
                if(FaultActive())
                {
                    f1 |= 0x400;
                }
                return f1;
            case 1:
                return (fault2 & 0x700) | (otw ? 0x80 : 0);
            default:
                return address < 8 ? regs[address] : 0;
            }
        }

        private void Write(int address, int data)
        {
            if(address == 3)
            {
                var lockField = (data >> 8) & 7;
                if(Locked)
                {
                    if(lockField == 3)
                    {
                        regs[3] = (regs[3] & 0xFF) | (3 << 8);
                        Log("UNLOCK");
                    }
                    return;
                }
                var keep = lockField == 6 ? 6 : 3;
                regs[3] = (data & 0xFF) | (keep << 8);
                if(keep == 6)
                {
                    Log("LOCK");
                }
                return;
            }
            if(address == 2)
            {
                if(Locked)
                {
                    data = (regs[2] & ~7) | (data & 7);
                }
                if((data & 1) != 0)
                {
                    ClearFaults();
                    Log("CLR_FLT");
                }
                regs[2] = data & 0x7FE;
                return;
            }
            if(Locked || address < 2 || address > 6)
            {
                return;
            }
            regs[address] = data & 0x7FF;
            if(address == 6 && (data & 0x400) != 0)
            {
                regs[6] |= 0x100;                   // CSA_FET sets LS_REF
            }
        }

        private void ClearFaults()
        {
            fault1 = fault2 = 0;
            if(!otsd)
            {
                fault1 &= ~0x40;
            }
            if(!retryMode)
            {
                ocpOff = false;
            }
            reportOnly = false;
        }

        private void ClearOcpBits()
        {
            fault1 &= ~0x23F;
            fault2 &= ~0x700;
        }

        private void ResetRegisters()
        {
            regs[0] = regs[1] = 0;
            regs[2] = 0x000;
            regs[3] = 0x3FF;
            regs[4] = 0x7FF;
            regs[5] = 0x159;
            regs[6] = 0x283;
            regs[7] = 0;
            retryMode = reportOnly = false;
        }

        private double So(int k)
        {
            Sync();
            return SenseVoltage(k);
        }

        private double SenseVoltage(int k)
        {
            if(sleeping || waking)
            {
                return 0;
            }
            var reference = (regs[6] & 0x200) != 0 ? Vref / 2 : Vref;
            if((regs[6] & (0x10 >> k)) != 0)
            {
                return reference;
            }
            var v = reference - CsaGain * Shunt * LowSideCurrent(k);
            return Math.Max(0, Math.Min(Vref, v));
        }

        private static readonly double[] VdsTable =
            { 0.06, 0.13, 0.2, 0.26, 0.31, 0.45, 0.53, 0.6, 0.68, 0.75, 0.94, 1.13, 1.3, 1.5, 1.7, 1.88 };

        private const double UvloFalling = 5.6, UvloRising = 5.8, OtwSet = 150, OtwHysteresis = 20, OtsdSet = 170,
            OtsdHysteresis = 10;
        private const double ResetMin = 8e-6, ResetMax = 40e-6, FollowTime = 50e-6, WakeTime = 1e-3;

        private readonly IAnalogInputs adc;
        private readonly int[] soChannel = new int[3];
        private readonly int[] regs = new int[8];
        private int fault1, fault2, byteCount, word, answer;
        private bool uvlo, sleeping, waking, otw, otsd, ocpOff, retryMode, reportOnly, outputsFollow;
        private double fellAt;
    }
}
