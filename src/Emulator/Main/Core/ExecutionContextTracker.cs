//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using System;

namespace Antmicro.Renode.Core
{
    /// <summary>
    /// Tells whether the current thread can have an execution context at all: it runs a CPU loop,
    /// or it holds a bus context (<c>SystemBus.SetThreadLocalContext</c>). Lets
    /// <see cref="Emulation.TryGetExecutionContext"/> answer other threads without visiting every machine.
    /// </summary>
    public static class ExecutionContextTracker
    {
        public static void Enter()
        {
            depth++;
        }

        public static void Exit()
        {
            depth--;
        }

        public static bool MayHaveContext => depth > 0;

        [ThreadStatic]
        private static int depth;
    }
}
