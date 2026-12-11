//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Miscellaneous;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Timers
{
    // One MPC5200 General Purpose Timer (MBAR + 0x600 + n * 0x10), as used by Linux's
    // mpc52xx_gpt driver and U-Boot: internal timer (mode GPIO + counter enable), one-shot or
    // continuous, interrupt on expiry, simple GPIO in/out on the timer pin, and the GPT0
    // watchdog. Input capture, output compare and PWM waveforms are not generated; their mode
    // bits are stored.
    //
    // Connections[0] is the timer pin when it is used as a GPIO output.
    public sealed class MPC5200_GPT : MPC5200_RegisterBlock, IGPIOReceiver, INumberedGPIOOutput
    {
        public MPC5200_GPT(IMachine machine, ulong ipbFrequency = 133333333, bool canBeWatchdog = false) : base(machine, 0x10)
        {
            this.canBeWatchdog = canBeWatchdog;
            IRQ = new GPIO();
            Connections = new System.Collections.Generic.Dictionary<int, IGPIO> { { 0, new GPIO() } };
            timer = new LimitTimer(machine.ClockSource, ipbFrequency, this, "gpt", 0x10000, Direction.Ascending, false, WorkMode.OneShot, true);
            timer.LimitReached += OnExpired;
            Reset();
        }

        public override void Reset()
        {
            mode = 0;
            count = 0;
            pwm = 0;
            status = 0;
            pinInput = false;
            timer.Reset();
            IRQ.Unset();
            Connections[0].Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            pinInput = value;
        }

        public GPIO IRQ { get; }

        public System.Collections.Generic.IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public ulong IpbFrequency
        {
            get => timer.Frequency;
            set => timer.Frequency = value;
        }

        protected override uint ReadRegister(long offset, uint mask)
        {
            switch(offset)
            {
            case 0x0: return mode;
            case 0x4: return count;
            case 0x8: return pwm;
            case 0xC:
                return status | (PinLevel() ? 0x100u : 0u);
            default:
                this.LogUnhandledRead(offset);
                return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value, uint mask)
        {
            switch(offset)
            {
            case 0x0:
                if((mask & 0xFF000000) != 0 && (value >> 24) == 0xA5)
                {
                    // watchdog ping: restart the count
                    if(IsWatchdog)
                    {
                        Restart();
                    }
                    mask &= 0x00FFFFFF;
                }
                var old = mode;
                mode = Merge(mode, value, mask) & 0x00FFFFFF;
                if(!canBeWatchdog)
                {
                    mode &= ~0x8000u;
                }
                else if((old & 0x8000) != 0)
                {
                    // once set, the watchdog enable can only be cleared by reset
                    mode |= 0x8000;
                }
                UpdateOutputs();
                if((mode & 0x1000) != (old & 0x1000) || (mode & 0x7) != (old & 0x7))
                {
                    Restart();
                }
                else
                {
                    timer.Mode = Continuous ? WorkMode.Periodic : WorkMode.OneShot;
                }
                UpdateInterrupt();
                break;
            case 0x4:
                count = Merge(count, value, mask);
                Restart();
                break;
            case 0x8:
                pwm = Merge(pwm, value, mask);
                break;
            case 0xC:
                // write 1 to clear the event bits
                status &= ~(value & mask & 0xF);
                UpdateInterrupt();
                break;
            default:
                this.LogUnhandledWrite(offset, value);
                break;
            }
        }

        private bool Continuous => (mode & 0x0400) != 0;

        private bool IsWatchdog => (mode & 0x8000) != 0;

        private bool CounterEnabled => (mode & 0x1000) != 0;

        // the internal timer runs when the pin is in GPIO mode (or the watchdog is on) and the
        // counter is enabled, which is what the drivers program
        private bool TimerMode => CounterEnabled && ((mode & 0x7) == 0x4 || (mode & 0x7) == 0x0 || IsWatchdog);

        private void Restart()
        {
            timer.Enabled = false;
            if(!TimerMode)
            {
                return;
            }
            var prescale = count >> 16;
            var ticks = count & 0xFFFF;
            timer.Divider = prescale == 0 ? 0x10000u : prescale;
            timer.Value = 0;
            timer.Limit = ticks == 0 ? 0x10000u : ticks;
            timer.Mode = Continuous ? WorkMode.Periodic : WorkMode.OneShot;
            timer.Enabled = true;
        }

        private void OnExpired()
        {
            if(IsWatchdog)
            {
                this.Log(LogLevel.Warning, "Watchdog expired, resetting the machine");
                machine.RequestReset();
                return;
            }
            status |= 0x1; // TEXP
            UpdateInterrupt();
        }

        private void UpdateInterrupt()
        {
            IRQ.Set((mode & 0x0100) != 0 && (status & 0xF) != 0);
        }

        private bool PinLevel()
        {
            if((mode & 0x7) == 0x4 && (mode & 0x20) != 0)
            {
                return (mode & 0x10) != 0;
            }
            return pinInput;
        }

        private void UpdateOutputs()
        {
            if((mode & 0x7) == 0x4 && (mode & 0x20) != 0)
            {
                Connections[0].Set((mode & 0x10) != 0);
            }
        }

        private uint mode, count, pwm, status;
        private bool pinInput;
        private readonly bool canBeWatchdog;
        private readonly LimitTimer timer;
    }
}
