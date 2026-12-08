//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
namespace Antmicro.Renode.Utilities.GDB
{
    /// <summary>
    /// A CPU that serves part of its address space itself (core registers mapped into data space,
    /// a window onto another space) answers GDB memory accesses there; the system bus gets the rest.
    /// </summary>
    public interface IGdbMemoryView
    {
        bool TryReadForGdb(ulong address, out byte value);

        bool TryWriteForGdb(ulong address, byte value);
    }
}
