//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;
using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.Concerto
{
    /// <summary>
    /// M3 external peripheral interface (EPI0, 0x400D0000; SPRUH22 chapter 20, MWare <c>hw_epi.h</c>) with one
    /// external memory device, <c>memory</c> (a MappedMemory that is not on the bus by itself; 64 MB in the
    /// platform: the SDRAM of TI's epi_sdram example, or the SRAM of epi_sram_8bit).
    /// <list type="bullet">
    /// <item>Registers: storage for CFG, BAUD, the mode configuration (SDRAMCFG/HB8CFG/HB16CFG/GPCFG at 0x10,
    /// CFG2 at 0x14, CFG3/4 and timing at 0x308–0x31C), the read channels, FIFOLVL, IM.</item>
    /// <item>ADDRMAP (0x1C): while CFG selects SDRAM, HB8 or HB16, ERADR maps <c>memory</c> at 0x60000000 (1) or
    /// 0x80000000 (2) for the M3; it is unmapped again when ERADR or the mode changes. Accesses go straight to
    /// the memory (bytes, half-words and words; the bus width and the HB8/HB16 address/data multiplexing are
    /// not modelled), up to the memory size (ERSZ is stored; addresses past the device are not aliased).</item>
    /// <item>STAT (0x60): INITSEQ is set for <c>sdramInitTime</c> after SDRAM mode is selected (the SDRAM
    /// power-up sequence, 100 µs by default), then reads 0; WFIFOCNT (0x204) reads 4 (the write FIFO is never
    /// full); RFIFOCNT 0.</item>
    /// </list>
    /// Not modelled: the peripheral (EPADR) and code (ECADR) windows, non-blocking reads, the general-purpose
    /// mode, µDMA and interrupts.
    /// </summary>
    public class Concerto_EPI : IDoubleWordPeripheral, IKnownSize
    {
        public Concerto_EPI(IMachine machine, ICPU cpu, MappedMemory memory, ulong sdramInitTimeMicroseconds = 100)
        {
            this.machine = machine;
            this.cpu = cpu;
            this.memory = memory;
            sdramInitTime = sdramInitTimeMicroseconds;
            Reset();
        }

        public long Size => 0x1000;

        public void Reset()
        {
            Unmap();
            values.Clear();
            initDone = machine.LocalTimeSource.ElapsedVirtualTime;
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case Stat:
                var initseq = Mode == 1 && machine.LocalTimeSource.ElapsedVirtualTime < initDone;
                return (initseq ? 0x40u : 0) | 0x80;     // INITSEQ, XFEMPTY
            case WFifoCount:
                return 4;
            case RFifoCount:
                return 0;
            default:
                return values.TryGetValue(offset, out var v) ? v : 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var oldMode = Mode;
            values[offset] = value;
            if(offset == Cfg && Mode == 1 && oldMode != 1)
            {
                initDone = machine.LocalTimeSource.ElapsedVirtualTime + Time.TimeInterval.FromMicroseconds(sdramInitTime);
            }
            if(offset == Cfg || offset == AddrMap)
            {
                UpdateMapping();
            }
        }

        private void UpdateMapping()
        {
            var eradr = (values.TryGetValue(AddrMap, out var m) ? m : 0) & 3;
            ulong target = Mode >= 1 && Mode <= 3 && (eradr == 1 || eradr == 2) ? (eradr == 1 ? 0x60000000UL : 0x80000000UL) : 0;
            if(target == mappedAt)
            {
                return;
            }
            Unmap();
            if(target != 0)
            {
                machine.SystemBus.Register(memory, new BusPointRegistration(target, 0, cpu));
                mappedAt = target;
                this.Log(LogLevel.Debug, "external memory mapped at 0x{0:X}", target);
            }
        }

        private void Unmap()
        {
            if(mappedAt != 0)
            {
                machine.SystemBus.UnregisterFromAddress(mappedAt, cpu);
                mappedAt = 0;
            }
        }

        private uint Mode => (values.TryGetValue(Cfg, out var v) ? v : 0) & 0xF;

        private const long Cfg = 0x00, AddrMap = 0x1C, Stat = 0x60, RFifoCount = 0x6C, WFifoCount = 0x204;

        private readonly Dictionary<long, uint> values = new Dictionary<long, uint>();
        private readonly IMachine machine;
        private readonly ICPU cpu;
        private readonly MappedMemory memory;
        private readonly ulong sdramInitTime;
        private Time.TimeInterval initDone;
        private ulong mappedAt;
    }
}
