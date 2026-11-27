//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System.Runtime.CompilerServices;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.STM32
{
    /// <summary>
    /// The cause of the last reset of a machine, kept across the reset: a watchdog records itself before it
    /// requests the reset, and the RCC reports it in its reset flags (RCC_CSR IWDGRSTF/WWDGRSTF...).
    /// </summary>
    public static class STM32_ResetCause
    {
        public static void Record(IMachine machine, Cause cause)
        {
            causes.AddOrUpdate(machine, new Holder { Value = cause });
        }

        /// <summary>Returns the recorded cause and forgets it (a later reset is a pin reset again).</summary>
        public static Cause Take(IMachine machine)
        {
            if(!causes.TryGetValue(machine, out var holder))
            {
                return Cause.None;
            }
            causes.Remove(machine);
            return holder.Value;
        }

        public enum Cause
        {
            None,
            IndependentWatchdog,
            WindowWatchdog,
            Software,
        }

        private static readonly ConditionalWeakTable<IMachine, Holder> causes = new ConditionalWeakTable<IMachine, Holder>();

        private class Holder
        {
            public Cause Value;
        }
    }
}
