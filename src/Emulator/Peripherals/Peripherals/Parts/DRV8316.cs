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
    /// TI DRV8316 three-phase integrated FET motor driver, SPI variant DRV8316R (data sheet SLVSF16B, April 2022).
    /// Register it on the SPI bus at its nSCS pin; GPIO inputs: 0 INHA, 1 INLA, 2 INHB, 3 INLB, 4 INHC, 5 INLC, 6 nSLEEP,
    /// 7 DRVOFF. Output <see cref="Fault"/> (nFAULT, open drain: high = released).
    /// <para>SPI (8.5.1.1): 16-bit words W0 (0 = write), A5..A0, P (parity: the 16 bits together have an even number of
    /// ones), D7..D0; answered in the same word with S7..S0 (the IC_STATUS byte) and D7..D0 (the register's content - for
    /// a write, the old content). A frame of other than 16 clocks sets SPI_SCLK_FLT, an address over 0x0C
    /// SPI_ADDR_FLT, a parity error SPI_PARITY; the frame is ignored. They latch until CLR_FLT or an nSLEEP reset pulse.
    /// The clock and address faults are SPI_FLT and pull nFAULT low (table 8-8, SPI_FLT_REP = 0, a bit the register map
    /// does not list); what a parity error does beyond its status bit is not stated: here it only sets that bit.
    /// The registers are reset on power-up and when the device sleeps; SPI is off while it sleeps (SDO reads 0).</para>
    /// <para>Registers (8.6, tables 8-13 to 8-26, reset values from there): 0x00 IC_STATUS (BK_FLT 6, SPI_FLT 5, OCP 4,
    /// NPOR 3 - 0 after a power-on reset or a wake-up until CLR_FLT, OVP 2, OT 1, FAULT 0), 0x01 STATUS1 (OTW 7, OTS 6,
    /// OCP_HC .. OCP_LA 5..0), 0x02 STATUS2 (OTP_ERR, BUCK_OCP, BUCK_UV, VCP_UV, SPI_PARITY 2, SPI_SCLK_FLT 1,
    /// SPI_ADDR_FLT 0), 0x03 CTRL1 (REG_LOCK 2:0: 110b locks all other registers, 011b unlocks; 0x00), 0x04 CTRL2
    /// (reserved 7:6 = 01b, SDO_MODE 5, SLEW 4:3, PWM_MODE 2:1, CLR_FLT 0 write-1-to-clear; 0x60), 0x05 CTRL3
    /// (PWM_100_DUTY_SEL 4, OVP_SEL 3, OVP_EN 2, OTW_REP 0; 0x46), 0x06 CTRL4 (DRV_OFF 7, OCP_CBC 6, OCP_DEG 5:4, OCP_RETRY
    /// 3, OCP_LVL 2, OCP_MODE 1:0; 0x10), 0x07 CTRL5 (ILIM_RECIR 6, EN_AAR 3, EN_ASR 2, CSA_GAIN 1:0; 0x00), 0x08 CTRL6
    /// (buck settings; 0x00), 0x09..0x0B (not described; kept as written), 0x0C CTRL10 (DLYCMP_EN, DLY_TARGET; 0x00).</para>
    /// <para>PWM modes (8.3.6.1, tables 8-5 and 8-6): 6x - INL/INH 00 Hi-Z, 01 high side, 10 low side, 11 Hi-Z; 3x -
    /// INL low Hi-Z, INL high: INH high = high side, low = low side. The current-limit variants (PWM_MODE 01b and 11b)
    /// switch like 6x / 3x here: the ILIM cycle-by-cycle current limit is not modelled. DRVOFF high (pin) or DRV_OFF
    /// (bit): all FETs off. Slew rate, dead time, AAR/ASR and the delay compensation are not modelled.</para>
    /// <para>Protection (8.3.12, table 8-9): over-current above OCP_LVL (16 A or 24 A) for OCP_DEG (0.2/0.6/1.25/1.6
    /// µs); OCP_MODE 00 latched (all FETs off, nFAULT low, until CLR_FLT or an nSLEEP reset pulse), 01 retry (off for
    /// 5 ms or 500 ms by OCP_RETRY), 10 report only, 11 off. VM under-voltage below 4.2 V (4.4 V rising, typical): off,
    /// registers reset. Over-voltage (OVP_EN): above 34 V (33 V falling) or, with OVP_SEL, 22 V (21 V falling): off until
    /// below. Thermal (<see cref="DieTemperature"/>, the one temperature standing for die and FETs): OTW above 170 °C
    /// (30 °C hysteresis), reported on nFAULT with OTW_REP; shutdown (OTS) at TTSD_FET 170 °C (30 °C hysteresis), which
    /// comes before the die's 185 °C TTSD. The buck regulator is not modelled.</para>
    /// <para>nSLEEP (8.4.1): low for tRST (20 to 40 µs) clears faults; low for longer: sleep. After nSLEEP rises from
    /// sleep the device is ready after tWAKE (1 ms, maximum).</para>
    /// <para>Current sense (8.3.10, figure 8-29): SOx = VREF/2 + G·i_low-side with the current into the low-side FET
    /// (from the phase to ground) and G = 0.15/0.3/0.6/1.2 V/A (CSA_GAIN), clamped to 0..VREF; to <c>adc</c> channels
    /// <c>soAChannel</c>/<c>soBChannel</c>/<c>soCChannel</c>.</para>
    /// <para>For tests: <see cref="Gates"/>, <see cref="Register"/>, <see cref="Mode"/>, <see cref="Events"/>.</para>
    /// </summary>
    public class DRV8316 : ThreePhaseDriver, ISPIPeripheral
    {
        public DRV8316(IMachine machine, BldcMotor motor = null, double vm = 24, IAnalogInputs adc = null, int soAChannel = -1,
            int soBChannel = -1, int soCChannel = -1, double vref = 3.3, bool nSleep = false)
            : base(machine, motor, vm, 8)
        {
            this.adc = adc;
            soChannel[0] = soAChannel;
            soChannel[1] = soBChannel;
            soChannel[2] = soCChannel;
            Vref = vref;
            Fault = new GPIO();
            SetPinDefault(6, nSleep);
            Reset();
            AttachMotor();
        }

        public GPIO Fault { get; }

        public double Vref { get; set; }

        public bool Sleeping => sleeping;
        public bool Ready => !sleeping && !waking && !uvlo;
        public bool Locked => (regs[3] & 7) == 6;
        public string Mode => new[] { "6x", "6x-ilim", "3x", "3x-ilim" }[(regs[4] >> 1) & 3];
        public double CsaGain => new[] { 0.15, 0.3, 0.6, 1.2 }[regs[7] & 3];
        public double OcpLevel => (regs[6] & 4) != 0 ? 24 : 16;

        public int Frames { get; private set; }

        public double SOA => So(0);
        public double SOB => So(1);
        public double SOC => So(2);

        public int Register(int address)
        {
            Sync();
            return ReadRegister(address);
        }

        public override void Reset()
        {
            base.Reset();
            ResetRegisters();
            status1 = status2 = 0;
            porSeen = true;
            uvlo = supplyVolts < UvloFalling;
            sleeping = !pin[6];
            waking = false;
            ocpOff = ovp = false;
            byteCount = word = answer = 0;
            Frames = 0;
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
                var address = (data >> 1) & 0x3F;
                answer = (IcStatus() << 8) | (address <= 0x0C ? ReadRegister(address) : 0);
                result = (byte)(answer >> 8);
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
            Sync();
            var w = word & 0xFFFF;
            word = 0;
            if(count != 2)
            {
                status2 |= 0x02;                    // SPI_SCLK_FLT
                Log("SPI-SCLK");
                Update();
                return;
            }
            if(Parity(w) != 0)
            {
                status2 |= 0x04;                    // SPI_PARITY
                Log("SPI-PARITY");
                Update();
                return;
            }
            var address = (w >> 9) & 0x3F;
            if(address > 0x0C)
            {
                status2 |= 0x01;                    // SPI_ADDR_FLT
                Log("SPI-ADDR");
                Update();
                return;
            }
            Frames++;
            if((w & 0x8000) == 0)
            {
                Write(address, w & 0xFF);
            }
            Update();
        }

        protected override void OnPin(int number, bool value, bool old)
        {
            if(number != 6 || value == old)
            {
                return;
            }
            if(!value)
            {
                fellAt = Now;
                StartTimer("sleep", ResetMax, () =>
                {
                    sleeping = true;
                    ResetRegisters();
                    status1 = status2 = 0;
                    ocpOff = false;
                    Log("SLEEP");
                });
                return;
            }
            if(sleeping)
            {
                sleeping = false;
                waking = true;
                porSeen = true;
                StartTimer("wake", WakeTime, () =>
                {
                    waking = false;
                    Log("WAKE");
                });
                return;
            }
            CancelTimer("sleep");
            if(Now - fellAt >= ResetMin)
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
                ocpOff = false;
                Log("UVLO");
            }
            else if(uvlo && now >= UvloRising)
            {
                uvlo = false;
                porSeen = true;
            }
            CheckOvp();
        }

        protected override void OnTemperatureChanged()
        {
            otw = temperature > OtwSet || (otw && temperature >= OtwSet - Hysteresis);
            if(otw)
            {
                status1 |= 0x80;
            }
            if(!ots && temperature > OtsSet)
            {
                ots = true;
                status1 |= 0x40;
                Log("OTS");
            }
            else if(ots && temperature < OtsSet - Hysteresis)
            {
                ots = false;
            }
        }

        protected override void ComputeGates(bool[] h, bool[] l)
        {
            var off = !Ready || ots || ovp || ocpOff || pin[7] || (regs[6] & 0x80) != 0;
            var threeX = (regs[4] & 4) != 0;
            for(var k = 0; k < 3; k++)
            {
                var inh = pin[2 * k];
                var inl = pin[2 * k + 1];
                if(off)
                {
                    h[k] = l[k] = false;
                }
                else if(threeX)
                {
                    h[k] = inl && inh;
                    l[k] = inl && !inh;
                }
                else
                {
                    h[k] = inh && !inl;
                    l[k] = inl && !inh;
                }
            }
        }

        protected override double OverCurrentLimit(int k, bool highSide)
        {
            return (regs[6] & 3) == 3 || !Ready ? 0 : OcpLevel;
        }

        protected override double OverCurrentDeglitch => new[] { 0.2e-6, 0.6e-6, 1.25e-6, 1.6e-6 }[(regs[6] >> 4) & 3];

        protected override void OnOverCurrent(int k, bool highSide)
        {
            status1 |= 1 << (2 * k + (highSide ? 1 : 0));
            ocpLatched = true;
            Log("OCP-" + (highSide ? "H" : "L") + "ABC"[k]);
            var mode = regs[6] & 3;
            if(mode == 0 || mode == 1)
            {
                ocpOff = true;
                retry = mode == 1;
                if(retry)
                {
                    StartTimer("retry", (regs[6] & 8) != 0 ? 0.5 : 5e-3, () =>
                    {
                        ocpOff = false;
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

        private void CheckOvp()
        {
            var high = (regs[5] & 8) != 0 ? 22 : 34;
            var low = (regs[5] & 8) != 0 ? 21 : 33;
            var was = ovp;
            ovp = (regs[5] & 4) != 0 && supplyVolts > (ovp ? low : high);
            if(ovp && !was)
            {
                Log("OVP");
            }
        }

        private bool FaultActive()
        {
            var reportOtw = (regs[5] & 1) != 0 && otw;
            var ocpReported = ocpLatched && (regs[6] & 3) != 3;
            return uvlo || ots || ovp || ocpOff || ocpReported || reportOtw || (status2 & 3) != 0;
        }

        private int IcStatus()
        {
            var s = 0;
            if((status2 & 3) != 0)
            {
                s |= 0x20;
            }
            if(ocpLatched)
            {
                s |= 0x10;
            }
            if(!porSeen)
            {
                s |= 0x08;                          // NPOR: 1 = no power-on reset since the last clear
            }
            if(ovp)
            {
                s |= 0x04;
            }
            if(ots || otw)
            {
                s |= 0x02;
            }
            if(FaultActive())
            {
                s |= 0x01;
            }
            return s;
        }

        private int ReadRegister(int address)
        {
            switch(address)
            {
            case 0: return IcStatus();
            case 1: return status1 | (otw ? 0x80 : 0) | (ots ? 0x40 : 0);
            case 2: return status2;
            default: return regs[address];
            }
        }

        private void Write(int address, int data)
        {
            if(address <= 2)
            {
                return;                             // status registers are read only
            }
            if(address == 3)
            {
                var field = data & 7;
                if(field == 6 || field == 3)
                {
                    regs[3] = (regs[3] & ~7) | field;
                    Log(field == 6 ? "LOCK" : "UNLOCK");
                }
                return;
            }
            if(Locked)
            {
                return;
            }
            if(address == 4 && (data & 1) != 0)
            {
                ClearFaults();
                Log("CLR_FLT");
                data &= ~1;
            }
            regs[address] = data & 0xFF;
            if(address == 5)
            {
                CheckOvp();
            }
        }

        private void ClearFaults()
        {
            status1 = 0;
            status2 = 0;
            porSeen = false;
            ocpLatched = false;
            if(!retry)
            {
                ocpOff = false;
            }
        }

        private void ResetRegisters()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[4] = Ctrl2Reset;
            regs[5] = 0x46;
            regs[6] = 0x10;
            retry = false;
            ocpLatched = false;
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
            var v = Vref / 2 + CsaGain * LowSideCurrent(k);
            return Math.Max(0, Math.Min(Vref, v));
        }

        private static int Parity(int w)
        {
            var p = 0;
            for(var i = 0; i < 16; i++)
            {
                p ^= (w >> i) & 1;
            }
            return p;
        }

        /// <summary>CTRL2 reset value from the register table (SLEW = 11b: 200 V/µs).</summary>
        public const int Ctrl2Reset = 0x60;

        private const double UvloFalling = 4.2, UvloRising = 4.4, OtwSet = 170, OtsSet = 170, Hysteresis = 30;
        private const double ResetMin = 20e-6, ResetMax = 40e-6, WakeTime = 1e-3;

        private readonly IAnalogInputs adc;
        private readonly int[] soChannel = new int[3];
        private readonly int[] regs = new int[13];
        private int status1, status2, byteCount, word, answer;
        private bool uvlo, sleeping, waking, otw, ots, ovp, ocpOff, retry, ocpLatched, porSeen;
        private double fellAt;
    }
}
