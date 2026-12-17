//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC33C (dsPIC33CK/CH) reset and oscillator block at 0x0F80: RCON (+0x00), OSCCON (+0x04), CLKDIV (+0x06),
    /// PLLFBD (+0x08), PLLDIV (+0x0A), OSCTUN (+0x0C), ACLKCON1/APLLFBD1/APLLDIV1/CANCLKCON/REFOCONL/H (stored), PMDCON (+0x20)
    /// and PMD1-PMD8 (+0x24-+0x32).
    ///
    /// Sources (DS70005349 / DS70005452 "Oscillator with High-Frequency PLL"): FRC 8 MHz, FRCDIVN = FRC / 2^FRCDIV
    /// (1..256 per CLKDIV.FRCDIV), LPRC 32 kHz, BFRC 8 MHz, primary = <c>oscillatorFrequency</c>.
    /// PLL: FPLLO = FPLLI x M / (N1 x N2 x N3) (M = PLLFBD.PLLFBDIV, N1 = CLKDIV.PLLPRE, N2/N3 = PLLDIV.POST1DIV/POST2DIV);
    /// FOSC = FPLLO / 2 when a PLL source is selected (the data sheet's examples: 8 MHz x 125 / 5 = 200 MHz is 50 MIPS;
    /// the reset dividers give 8 x 150 / 4 = 300 MHz, "150 MHz system clock"), Fcy = FP = FOSC / 2. AFVCO/3 for the UART
    /// baud clock is not modelled (APLL registers are stored only).
    /// Reset source from FOSCSEL.FNOSC (ISA 0x2BF18 bits 2:0), FOSC.FCKSM (0x2BF1C bits 7:6) allows OSCCON switches
    /// (FCKSM = 1x: no switching); a switch (NOSC + OSWEN) completes at once, LOCK reads 1 on a PLL source.
    /// The OSCCON unlock sequence (__builtin_write_OSCCONH/L) is not enforced. RCON: POR/BOR at power-up, SWR after RESET,
    /// TRAPR/IOPUWR after the core's trap and illegal-opcode resets, SLEEP/IDLE after PWRSAV.
    /// Not modelled: the watchdog (FWDT), fail-safe clock monitor, Doze (DOZEN), two-speed start-up.
    /// PMD bits for <see cref="ModuleDisabled"/>: PMD1 = 0-15, PMD2 = 16-31 ... PMD8 = 112-127 (U1MD = 5, T1MD = 11, CCPnMD = 16 + n - 1).
    /// </summary>
    public class dsPIC33C_Oscillator : dsPIC30_Sfr, IdsPIC_System
    {
        public dsPIC33C_Oscillator(IMachine machine, dsPIC33 cpu, ulong oscillatorFrequency = 8000000, ulong configBase = 0x2BF00,
            ulong cpuFrequency = 0) : base(machine, 0x40)
        {
            this.cpu = cpu;
            primary = oscillatorFrequency;
            this.configBase = configBase;
            fixedFcy = cpuFrequency;
            cpu.ResetRequested += reason =>
            {
                pendingReset = reason == 0 ? RconSwr : reason == 1 ? RconIopuwr : RconTrapr;
                machine.RequestReset();
            };
            cpu.PowerSave += sleep =>
            {
                rcon |= (ushort)(sleep ? RconSleep : RconIdle);
                SetPower(sleep ? dsPIC30_PowerState.Sleep : dsPIC30_PowerState.Idle);
            };
            cpu.Woken += () => SetPower(dsPIC30_PowerState.Run);
            pendingReset = RconPor | RconBor;
            machine.StateChanged += (m, args) =>
            {
                if(args.CurrentState == MachineStateChangedEventArgs.State.Started && !started)
                {
                    started = true;
                    ResetClock();
                }
            };
            Reset();
        }

        public ulong CpuFrequency { get; private set; }
        public ulong OscillatorFrequency { get; private set; }
        public dsPIC30_PowerState PowerState { get; private set; }
        public event Action<ulong> ClockChanged;
        public event Action<dsPIC30_PowerState> PowerChanged;

        /// <summary>RPCON.IOLOCK is in the pin select block on this family; this block never locks.</summary>
        public bool ModuleDisabled(int bit) => bit >= 0 && bit < 128 && (pmd[bit / 16] & (1 << (bit % 16))) != 0;

        public override void Reset()
        {
            rcon = (ushort)(rcon & (RconSleep | RconIdle | RconWdto) | pendingReset);
            rcon &= unchecked((ushort)~(RconSleep | RconIdle));
            pendingReset = 0;
            clkdiv = 0x3001;
            pllfbd = 0x0096;
            plldiv = 0x0031;
            osctun = 0;
            Array.Clear(pmd, 0, pmd.Length);
            Array.Clear(other, 0, other.Length);
            pmdcon = 0;
            SetPower(dsPIC30_PowerState.Run);
            if(started)
            {
                ResetClock();
            }
            else
            {
                osccon = 0;
                Apply();
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0x00: return rcon;
            case 0x04: return osccon;
            case 0x06: return clkdiv;
            case 0x08: return pllfbd;
            case 0x0A: return plldiv;
            case 0x0C: return osctun;
            case 0x20: return pmdcon;
            default:
                if(offset >= 0x24 && offset < 0x34)
                {
                    return pmd[(offset - 0x24) / 2];
                }
                return other[(offset / 2) % other.Length];
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0x00: rcon = (ushort)(Merge(rcon, value, mask) & 0xC3DF); break;
            case 0x04:
            {
                var v = Merge(osccon, value, mask);
                var cosc = (osccon >> 12) & 7;
                if((v & 1) != 0 && ((Config(0x1C) >> 6) & 3) < 2 && !Bit(osccon, 7))
                {
                    cosc = (v >> 8) & 7;                          // OSWEN: the switch completes at once
                }
                osccon = (ushort)((v & 0x0788) | (cosc << 12));   // NOSC, CLKLOCK, CF; OSWEN reads 0 when done
                Apply();
                break;
            }
            case 0x06: clkdiv = (ushort)(Merge(clkdiv, value, mask) & 0xFF3F); Apply(); break;
            case 0x08: pllfbd = (ushort)(Merge(pllfbd, value, mask) & 0x0FFF); Apply(); break;
            case 0x0A: plldiv = (ushort)(Merge(plldiv, value, mask) & 0x0377); Apply(); break;
            case 0x0C: osctun = (ushort)(Merge(osctun, value, mask) & 0x003F); Apply(); break;
            case 0x20: pmdcon = (ushort)(Merge(pmdcon, value, mask) & 0x0800); break;
            default:
                if(offset >= 0x24 && offset < 0x34)
                {
                    pmd[(offset - 0x24) / 2] = Merge(pmd[(offset - 0x24) / 2], value, mask);
                }
                else
                {
                    other[(offset / 2) % other.Length] = Merge(other[(offset / 2) % other.Length], value, mask);
                }
                break;
            }
        }

        private void ResetClock()
        {
            var fnosc = Config(0x18) & 7;
            osccon = (ushort)((fnosc << 12) | (fnosc << 8));
            Apply();
        }

        private ushort Config(ulong offset)
        {
            try
            {
                var word = machine.SystemBus.ReadDoubleWord(dsPIC33.ProgramAddress(configBase + offset)) & 0xFFFF;
                return (ushort)word;
            }
            catch(Exception)
            {
                return 0xFFFF;
            }
        }

        private double Pll(double fin)
        {
            var n1 = Math.Max(1, clkdiv & 0xF);
            var m = Math.Max(1, pllfbd & 0xFF);
            var n2 = Math.Max(1, (plldiv >> 4) & 7);
            var n3 = Math.Max(1, plldiv & 7);
            return fin * m / (n1 * n2 * n3);
        }

        private void Apply()
        {
            var frc = Frc * (1 + TunePercent() / 100.0);
            double fosc;
            var pll = false;
            switch((osccon >> 12) & 7)
            {
            case 0: fosc = frc; break;
            case 1: fosc = Pll(frc) / 2; pll = true; break;
            case 2: fosc = primary; break;
            case 3: fosc = Pll(primary) / 2; pll = true; break;
            case 5: fosc = Lprc; break;
            case 6: fosc = Frc; break;
            case 7: fosc = frc / (1 << new[] { 0, 1, 2, 3, 4, 5, 6, 8 }[(clkdiv >> 8) & 7]); break;
            default: fosc = frc; break;
            }
            osccon = (ushort)(pll ? osccon | 0x20 : osccon & ~0x20);
            OscillatorFrequency = (ulong)fosc;
            SetFcy(fixedFcy > 0 ? fixedFcy : (ulong)(fosc / 2));
        }

        // OSCTUN: 6-bit two's complement, 0.047 % steps (+/-1.5 %)
        private double TunePercent()
        {
            var t = osctun & 0x3F;
            if(t >= 32)
            {
                t -= 64;
            }
            return t * 0.047;
        }

        private void SetFcy(ulong fcy)
        {
            fcy = Math.Max(1, fcy);
            var changed = fcy != CpuFrequency;
            CpuFrequency = fcy;
            var mips = (uint)Math.Max(1, Math.Round(fcy / 1e6));
            if(cpu.PerformanceInMips != mips)
            {
                cpu.PerformanceInMips = mips;
            }
            if(changed)
            {
                this.Log(LogLevel.Debug, "Fcy {0} Hz", fcy);
                ClockChanged?.Invoke(fcy);
            }
        }

        private void SetPower(dsPIC30_PowerState state)
        {
            if(PowerState == state)
            {
                return;
            }
            PowerState = state;
            PowerChanged?.Invoke(state);
        }

        private ushort rcon, osccon, clkdiv, pllfbd, plldiv, osctun, pmdcon;
        private ushort pendingReset;
        private bool started;
        private readonly ushort[] pmd = new ushort[8];
        private readonly ushort[] other = new ushort[0x20];
        private readonly dsPIC33 cpu;
        private readonly double primary;
        private readonly ulong configBase;
        private readonly ulong fixedFcy;

        private const double Frc = 8000000;
        private const double Lprc = 32000;
        private const ushort RconPor = 0x0001, RconBor = 0x0002, RconIdle = 0x0004, RconSleep = 0x0008, RconWdto = 0x0010,
            RconSwr = 0x0040, RconIopuwr = 0x4000, RconTrapr = 0x8000;
    }
}
