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
    /// TI DRV8301 three-phase gate driver with two current-shunt amplifiers, configured over SPI (data sheet SLOS719F,
    /// January 2016). Register it on the SPI bus at its nSCS pin; GPIO inputs: 0 INH_A, 1 INL_A, 2 INH_B, 3 INL_B,
    /// 4 INH_C, 5 INL_C, 6 EN_GATE, 7 DC_CAL. Outputs <see cref="Fault"/> (nFAULT) and <see cref="OverCurrentWarning"/>
    /// (nOCTW), open drain: high = released.
    /// <para>SPI (7.5): 16-bit words, W0 (1 = read) A3..A0 D10..D0 in, F A3..A0 D10..D0 out; the response to word N is
    /// shifted out during word N + 1: a read returns the register, a write returns Status Register 1. A frame of other
    /// than 16 clocks is a frame error: ignored, and the next response is F = 1 with all other bits 0. SPI does not work
    /// while EN_GATE is low (and SDO is read as 0 then) or before the device is ready (tSPI_READY, 5 ms typical after
    /// EN_GATE rises); the registers revert to their defaults after a full EN_GATE reset and in PVDD under-voltage.</para>
    /// <para>Registers (7.6, tables 9-13): Status 1 (0x00): FAULT, GVDD_UV, PVDD_UV, OTSD, OTW, FETHA_OC .. FETLC_OC;
    /// Status 2 (0x01): GVDD_OV (bit 7), device ID (bits 3..0; the table gives all default values as zero, so the ID
    /// reads 0 - the real value is not stated); Control 1 (0x02): GATE_CURRENT (1:0), GATE_RESET (2, self-clearing:
    /// resets the gate driver's latched faults and the status registers), PWM_MODE (3: 0 = 6-PWM, 1 = 3-PWM), OCP_MODE
    /// (5:4: current limit, OC latch shut down, report only, disabled), OC_ADJ_SET (10:6, table 13: 0.060 to 2.400 V);
    /// Control 2 (0x03): OCTW_MODE (1:0: OT and OC, OT only, OC only), GAIN (3:2: 10, 20, 40, 80 V/V), DC_CAL_CH1 (4),
    /// DC_CAL_CH2 (5), OC_TOFF (6: cycle by cycle / off-time). All defaults 0.</para>
    /// <para>Gates (tables 1, 2): 6-PWM: GH = INH and not INL, GL = INL and not INH; 3-PWM: GH = INH, GL = not INH.
    /// Dead time (DTC pin, 50-500 ns) is not modelled.</para>
    /// <para>Over-current (7.3.4.1): VDS = I · <c>rdsOn</c> of a conducting FET above the OC_ADJ_SET level for the
    /// 1.5 µs sensing response time. Current limit mode: that FET is off until its half-bridge's next PWM cycle (the
    /// next edge of its INH/INL; OC_TOFF = 1: or 64 µs, whichever comes first) and nOCTW is low for 64 µs or until
    /// that edge. Latch mode: both FETs of the half-bridge off, nFAULT low, latched until GATE_RESET or a quick EN_GATE
    /// reset. Report only: status bit and the 64 µs nOCTW pulse. The FETxx_OC bits latch until the next SPI read
    /// command (cleared after that read has taken its answer).</para>
    /// <para>EN_GATE (7.4.1): low turns the gates off at once; a low pulse under 10 µs is a quick fault reset
    /// (registers kept, SPI works); 10 to 20 µs makes the device unresponsive until a power cycle (PVDD below its UV
    /// level); over 20 µs is a full reset (registers to defaults) and the device is ready 5 ms after EN_GATE rises
    /// (tpd,R_GATE-OP). nFAULT is low until the gate driver is ready (7.3.4.5). PVDD under-voltage below 5.9 V
    /// (6 V rising), GVDD under 8 V: gates off, nFAULT low, not latched. GVDD over 16 V: latched until a full EN_GATE
    /// reset. Temperature (<see cref="DieTemperature"/>): OTW above 130 °C (cleared below 115 °C), OTSD above 150 °C,
    /// latched until GATE_RESET or an EN_GATE reset once below 130 °C.</para>
    /// <para>Shunt amplifiers (7.3.2): SO = VREF/2 - G·(SN - SP) with SP on the ground side of a low-side shunt
    /// (<c>shunt</c> Ω) in phase <c>so1Phase</c> / <c>so2Phase</c> (A and B by default; the placement is the board's):
    /// SO = VREF/2 + G·shunt·i_phase while that leg's low side conducts. DC_CAL (pin or bit) shorts the inputs: VREF/2.
    /// SO1/SO2 go to <c>adc</c> channels <c>so1Channel</c> / <c>so2Channel</c>, clamped to 0..<c>soMax</c> (swing not
    /// stated: 6 V); 0 V while EN_GATE is low. The buck converter is not modelled.</para>
    /// <para>A <see cref="BldcMotor"/> (constructor <c>motor</c>) is driven from the gates: GH on = PVDD, GL on = ground.
    /// For tests: <see cref="Gates"/>, <see cref="Status1"/>, <see cref="Control1"/>, <see cref="Control2"/>,
    /// <see cref="Events"/>, <see cref="Frames"/>.</para>
    /// </summary>
    public class DRV8301 : ThreePhaseDriver, ISPIPeripheral
    {
        public DRV8301(IMachine machine, BldcMotor motor = null, double pvdd = 24, IAnalogInputs adc = null,
            int so1Channel = -1, int so2Channel = -1, double vref = 3.3, double shunt = 0.01, double rdsOn = 0.005,
            int so1Phase = 0, int so2Phase = 1, double soMax = 6.0, bool enGate = false)
            : base(machine, motor, pvdd, 8)
        {
            this.adc = adc;
            this.so1Channel = so1Channel;
            this.so2Channel = so2Channel;
            Vref = vref;
            Shunt = shunt;
            RdsOn = rdsOn;
            sensePhase[0] = so1Phase;
            sensePhase[1] = so2Phase;
            this.soMax = soMax;
            Fault = new GPIO();
            OverCurrentWarning = new GPIO();
            SetPinDefault(6, enGate);
            Reset();
            AttachMotor();
        }

        public GPIO Fault { get; }
        public GPIO OverCurrentWarning { get; }

        public double Vref { get; set; }
        public double Shunt { get; set; }
        public double RdsOn { get; set; }

        public double GvddVoltage
        {
            get => gvdd;
            set
            {
                Sync();
                gvdd = value;
                if(gvdd > GvddOv && Ready && !gvddOv)
                {
                    gvddOv = true;
                    Log("GVDD-OV");
                }
                Update();
            }
        }

        public bool Ready => pin[6] && !starting && !Unresponsive && !PvddUv;
        public bool Unresponsive { get; private set; }
        public bool PvddUv => supplyVolts < (pvddUv ? PvddUvRising : PvddUvFalling);

        public int Status1 => ReadRegister(0);
        public int Status2 => ReadRegister(1);
        public int Control1 => control1;
        public int Control2 => control2;
        public int Gain => GainTable[(control2 >> 2) & 3];
        public string Mode => (control1 & 8) != 0 ? "3-PWM" : "6-PWM";
        public double OcAdjVolts => OcAdjTable[(control1 >> 6) & 31];

        /// <summary>Valid 16-bit SPI words decoded, and frame errors.</summary>
        public int Frames { get; private set; }
        public int FrameErrors { get; private set; }

        public double SO1 => So(0);
        public double SO2 => So(1);

        public override void Reset()
        {
            base.Reset();
            control1 = control2 = 0;
            ocBits = 0;
            otsd = otw = gvddOv = Unresponsive = false;
            gvdd = 11;
            pvddUv = supplyVolts < PvddUvFalling;
            for(var k = 0; k < 3; k++)
            {
                cbcHigh[k] = cbcLow[k] = latch[k] = false;
            }
            octwPulse = false;
            response = 0;
            byteCount = 0;
            word = 0;
            Frames = FrameErrors = 0;
            starting = false;
            fellAt = double.NegativeInfinity;
            if(pin[6])
            {
                StartUp();
            }
            Update();
        }

        public byte Transmit(byte data)
        {
            if(!Ready && !quickReset)
            {
                byteCount++;
                return 0;
            }
            byte answer;
            if(byteCount == 0)
            {
                answer = (byte)(response >> 8);
            }
            else if(byteCount == 1)
            {
                answer = (byte)response;
            }
            else
            {
                answer = 0;
            }
            word = (word << 8) | data;
            byteCount++;
            return answer;
        }

        public void FinishTransmission()
        {
            var count = byteCount;
            byteCount = 0;
            if(count == 0)
            {
                return;
            }
            if(!Ready && !quickReset)
            {
                return;
            }
            Sync();
            if(count != 2)
            {
                FrameErrors++;
                response = 0x8000;
                word = 0;
                return;
            }
            Frames++;
            var w = word & 0xFFFF;
            word = 0;
            var read = (w & 0x8000) != 0;
            var address = (w >> 11) & 15;
            var data = w & 0x7FF;
            if(read)
            {
                response = (address << 11) | (ReadRegister(address) & 0x7FF);
                ocBits = 0;                         // the OC status bits latch until the next read command
            }
            else
            {
                if(address == 2)
                {
                    control1 = data & ~4;           // GATE_RESET reverts to 0
                    if((data & 4) != 0)
                    {
                        GateReset();
                    }
                }
                else if(address == 3)
                {
                    control2 = data & 0x7F;
                }
                response = ReadRegister(0);
            }
            Update();
        }

        protected override void OnPin(int number, bool value, bool old)
        {
            if(number < 6 && value != old)
            {
                // a new PWM cycle of this half-bridge ends a cycle-by-cycle / off-time limit
                var k = number / 2;
                if(cbcHigh[k] || cbcLow[k])
                {
                    cbcHigh[k] = cbcLow[k] = false;
                    octwPulse = false;
                }
                return;
            }
            if(number != 6 || value == old)
            {
                return;
            }
            var now = Now;
            if(!value)
            {
                fellAt = now;
                quickReset = !starting && !Unresponsive && !PvddUv;    // a short pulse keeps the blocks (and SPI) running
                return;
            }
            var low = now - fellAt;
            quickReset = false;
            if(low < QuickReset)
            {
                GateReset();
                Log("QUICK-RESET");
            }
            else if(low <= FullReset)
            {
                Unresponsive = true;
                Log("UNRESPONSIVE");
            }
            else
            {
                control1 = control2 = 0;
                ocBits = 0;
                gvddOv = gvdd > GvddOv;
                GateReset();
                Log("FULL-RESET");
                StartUp();
            }
        }

        protected override void OnSupplyChanged(double old, double now)
        {
            var wasUv = pvddUv;
            pvddUv = now < (pvddUv ? PvddUvRising : PvddUvFalling);
            if(pvddUv && !wasUv)
            {
                control1 = control2 = 0;            // registers revert to their defaults in PVDD_UV
                Unresponsive = false;               // a power cycle
                Log("PVDD-UV");
            }
            else if(!pvddUv && wasUv)
            {
                Log("PVDD-OK");
            }
        }

        protected override void OnTemperatureChanged()
        {
            if(temperature > OtsdSet && !otsd)
            {
                otsd = true;
                Log("OTSD");
            }
            otw = temperature > OtwSet || (otw && temperature >= OtwClear);
        }

        protected override void ComputeGates(bool[] h, bool[] l)
        {
            var uv = PvddUv || gvdd < GvddUv;
            var off = !Ready || uv || gvddOv || otsd;
            var threePwm = (control1 & 8) != 0;
            for(var k = 0; k < 3; k++)
            {
                var inh = pin[2 * k];
                var inl = pin[2 * k + 1];
                bool hi, lo;
                if(threePwm)
                {
                    hi = inh;
                    lo = !inh;
                }
                else
                {
                    hi = inh && !inl;
                    lo = inl && !inh;
                }
                if(off || latch[k])
                {
                    hi = lo = false;
                }
                h[k] = hi && !cbcHigh[k];
                l[k] = lo && !cbcLow[k];
            }
        }

        protected override double OverCurrentLimit(int k, bool highSide)
        {
            var mode = (control1 >> 4) & 3;
            if(mode == 3 || !Ready)
            {
                return 0;
            }
            return OcAdjVolts / RdsOn;
        }

        protected override double OverCurrentDeglitch => 1.5e-6;

        protected override void OnOverCurrent(int k, bool highSide)
        {
            var bit = 1 << (5 - 2 * k - (highSide ? 0 : 1));
            ocBits |= bit;
            var name = "FET" + (highSide ? "H" : "L") + "ABC"[k] + "_OC";
            var mode = (control1 >> 4) & 3;
            switch(mode)
            {
            case 0:
                if(highSide)
                {
                    cbcHigh[k] = true;
                }
                else
                {
                    cbcLow[k] = true;
                }
                Log(name);
                Pulse();
                if((control2 & 0x40) != 0)
                {
                    StartTimer("toff" + k, OcPulse, () => { cbcHigh[k] = cbcLow[k] = false; });
                }
                break;
            case 1:
                if(!latch[k])
                {
                    latch[k] = true;
                    Log(name + "-LATCH");
                }
                break;
            case 2:
                Log(name + "-REPORT");
                Pulse();
                break;
            }
        }

        protected override void UpdateOutputs()
        {
            Fault.Set(!FaultActive(true));
            var mode = control2 & 3;
            var reportOt = mode == 0 || mode == 1;
            var reportOc = mode == 0 || mode >= 2;
            OverCurrentWarning.Set(!((reportOt && (otw || otsd)) || (reportOc && octwPulse)));
        }

        protected override void PushSense()
        {
            if(adc == null)
            {
                return;
            }
            if(so1Channel >= 0)
            {
                adc.SetVoltage(so1Channel, SenseVoltage(0));
            }
            if(so2Channel >= 0)
            {
                adc.SetVoltage(so2Channel, SenseVoltage(1));
            }
        }

        private bool FaultActive(bool withStartUp)
        {
            var uv = PvddUv || gvdd < GvddUv;
            var latched = latch[0] || latch[1] || latch[2];
            return (withStartUp && !Ready) || uv || gvddOv || otsd || latched;
        }

        private int ReadRegister(int address)
        {
            switch(address)
            {
            case 0:
                var v = ocBits & 0x3F;
                if(otw)
                {
                    v |= 1 << 6;
                }
                if(otsd)
                {
                    v |= 1 << 7;
                }
                if(PvddUv)
                {
                    v |= 1 << 8;
                }
                if(gvdd < GvddUv)
                {
                    v |= 1 << 9;
                }
                if(FaultActive(false))
                {
                    v |= 1 << 10;
                }
                return v;
            case 1: return gvddOv ? 1 << 7 : 0;
            case 2: return control1;
            case 3: return control2;
            default: return 0;
            }
        }

        private void GateReset()
        {
            for(var k = 0; k < 3; k++)
            {
                latch[k] = cbcHigh[k] = cbcLow[k] = false;
            }
            octwPulse = false;
            ocBits = 0;
            if(temperature < OtsdClear)
            {
                otsd = false;
            }
        }

        private void Pulse()
        {
            octwPulse = true;
            StartTimer("octw", OcPulse, () => octwPulse = false);
        }

        private void StartUp()
        {
            starting = true;
            StartTimer("start", StartUpTime, () =>
            {
                starting = false;
                if(pin[6] && !Unresponsive)
                {
                    Log("READY");
                }
            });
        }

        private double So(int amp)
        {
            Sync();
            return SenseVoltage(amp);
        }

        private double SenseVoltage(int amp)
        {
            if(!pin[6] || Unresponsive)
            {
                return 0;
            }
            if(pin[7] || (control2 & (amp == 0 ? 0x10 : 0x20)) != 0)
            {
                return Vref / 2;
            }
            var v = Vref / 2 - Gain * Shunt * LowSideCurrent(sensePhase[amp]);
            return Math.Max(0, Math.Min(soMax, v));
        }

        private static readonly int[] GainTable = { 10, 20, 40, 80 };
        private static readonly double[] OcAdjTable =
        {
            0.060, 0.068, 0.076, 0.086, 0.097, 0.109, 0.123, 0.138, 0.155, 0.175, 0.197, 0.222, 0.250, 0.282, 0.317, 0.358,
            0.403, 0.454, 0.511, 0.576, 0.648, 0.730, 0.822, 0.926, 1.043, 1.175, 1.324, 1.491, 1.679, 1.892, 2.131, 2.400
        };

        private const double PvddUvFalling = 5.9, PvddUvRising = 6.0, GvddUv = 8.0, GvddOv = 16.0;
        private const double OtwSet = 130, OtwClear = 115, OtsdSet = 150, OtsdClear = 130;
        private const double QuickReset = 10e-6, FullReset = 20e-6, StartUpTime = 5e-3, OcPulse = 64e-6;

        private readonly IAnalogInputs adc;
        private readonly int so1Channel, so2Channel;
        private readonly double soMax;
        private readonly int[] sensePhase = new int[2];
        private readonly bool[] cbcHigh = new bool[3], cbcLow = new bool[3], latch = new bool[3];
        private int control1, control2, ocBits, response, byteCount, word;
        private bool otsd, otw, gvddOv, pvddUv, octwPulse, starting, quickReset;
        private double gvdd = 11, fellAt = double.NegativeInfinity;
    }
}
