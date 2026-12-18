//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    // NXP RGPIO as on MCX A/N/W (GPIO0-n, 32 pins each), register map from the device headers (MCXA153.h GPIO_Type):
    // 0x00 VERID, 0x04 PARAM, 0x40 PDOR, 0x44 PSOR, 0x48 PCOR, 0x4C PTOR, 0x50 PDIR, 0x54 PDDR (1 = output), 0x58 PIDR
    // (1 = input disabled: reads 0), 0x60-0x7F PDR[n] (one byte per pin), 0x80 + 4 n ICR[n] (IRQC b19:16, IRQS b20,
    // ISF b24 write-1-to-clear), 0x100 GICLR / 0x104 GICHR (WE b31:16 selects pins 0-15 / 16-31, b15:0 the ICR value),
    // 0x120 ISFR0 (write 1 clears). IRQC encodings from fsl_gpio.h: 1-3 flag + DMA on rising/falling/either edge, 5-7 flag
    // only, 8 interrupt on logic 0, 9 rising, 0xA falling, 0xB either edge, 0xC logic 1. IRQ is the port's interrupt (the
    // ISF of a pin with IRQC 8-0xC; IRQS selects interrupt 0 or 1, both are ORed onto IRQ here).
    // Inputs read the level given with OnGPIO; before any is given they read 0 (the PORT block's pull resistors are not
    // seen here). Not modelled: DMA requests, the trigger outputs (IRQC 0xD/0xE), secure/privilege access control.
    public class NXP_RGPIO : BaseGPIOPort, IDoubleWordPeripheral, IBytePeripheral, IKnownSize
    {
        public NXP_RGPIO(IMachine machine, int numberOfPins = 32) : base(machine, numberOfPins)
        {
            IRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            pdor = pddr = pidr = external = isf = 0;
            for(var i = 0; i < 32; i++)
            {
                icr[i] = 0;
            }
            level = 0;
            IRQ.Unset();
        }

        public long Size => 0x1000;
        public GPIO IRQ { get; }

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number))
            {
                return;
            }
            external = value ? external | (1u << number) : external & ~(1u << number);
            Update();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= 0x60 && offset < 0x80)
            {
                return (uint)(ReadByte(offset) | (ReadByte(offset + 1) << 8) | (ReadByte(offset + 2) << 16) | (ReadByte(offset + 3) << 24));
            }
            if(offset >= 0x80 && offset < 0x100)
            {
                var n = (int)((offset - 0x80) / 4);
                return icr[n] | (((isf >> n) & 1) << 24);
            }
            switch(offset)
            {
            case 0x00: case 0x04: return 0;  // VERID, PARAM: their values are not in the sources read
            case 0x40: return pdor;
            case 0x44: case 0x48: case 0x4C: return 0;
            case 0x50: return Levels() & ~pidr;
            case 0x54: return pddr;
            case 0x58: return pidr;
            case 0x120: return isf;
            case 0x100: case 0x104: return 0;
            default:
                this.Log(LogLevel.Warning, "Read from unhandled offset 0x{0:X}", offset);
                return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= 0x60 && offset < 0x80)
            {
                for(var i = 0; i < 4; i++)
                {
                    WriteByte(offset + i, (byte)(value >> (8 * i)));
                }
                return;
            }
            if(offset >= 0x80 && offset < 0x100)
            {
                var n = (int)((offset - 0x80) / 4);
                icr[n] = value & 0x001F0000;
                if((value & (1u << 24)) != 0)
                {
                    isf &= ~(1u << n);
                }
                Update();
                return;
            }
            switch(offset)
            {
            case 0x40: pdor = value; break;
            case 0x44: pdor |= value; break;
            case 0x48: pdor &= ~value; break;
            case 0x4C: pdor ^= value; break;
            case 0x54: pddr = value; break;
            case 0x58: pidr = value; break;
            case 0x100: case 0x104:
                var first = offset == 0x100 ? 0 : 16;
                for(var i = 0; i < 16; i++)
                {
                    if((value & (1u << (16 + i))) != 0)
                    {
                        icr[first + i] = (value & 0xFFFF) << 16 & 0x001F0000;
                    }
                }
                break;
            case 0x120: isf &= ~value; break;
            default:
                this.Log(LogLevel.Warning, "Write 0x{0:X} to unhandled offset 0x{1:X}", value, offset);
                return;
            }
            Update();
        }

        public byte ReadByte(long offset)
        {
            if(offset >= 0x60 && offset < 0x80)
            {
                var n = (int)(offset - 0x60);
                return (byte)((((pddr >> n) & 1) != 0 ? (pdor >> n) : (Levels() & ~pidr) >> n) & 1);
            }
            return (byte)(ReadDoubleWord(offset & ~3L) >> (int)(8 * (offset & 3)));
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset >= 0x60 && offset < 0x80)
            {
                var n = (int)(offset - 0x60);
                pdor = (value & 1) != 0 ? pdor | (1u << n) : pdor & ~(1u << n);
                Update();
                return;
            }
            this.Log(LogLevel.Warning, "Byte write 0x{0:X} to 0x{1:X} ignored", value, offset);
        }

        private uint Levels() => (pdor & pddr) | (external & ~pddr);

        private void Update()
        {
            var now = Levels() & ~pidr;
            var rising = now & ~level;
            var falling = ~now & level;
            for(var n = 0; n < NumberOfConnections; n++)
            {
                var bit = 1u << n;
                if((pddr & bit) != 0)
                {
                    Connections[n].Set((pdor & bit) != 0);
                }
                var mode = (icr[n] >> 16) & 0xF;
                bool hit;
                switch(mode)
                {
                case 1: case 5: case 9: hit = (rising & bit) != 0; break;
                case 2: case 6: case 0xA: hit = (falling & bit) != 0; break;
                case 3: case 7: case 0xB: hit = ((rising | falling) & bit) != 0; break;
                case 8: hit = (now & bit) == 0; break;
                case 0xC: hit = (now & bit) != 0; break;
                default: hit = false; break;
                }
                if(hit)
                {
                    isf |= bit;
                }
            }
            level = now;
            var interrupting = false;
            for(var n = 0; n < NumberOfConnections; n++)
            {
                var mode = (icr[n] >> 16) & 0xF;
                if(mode >= 8 && mode <= 0xC && (isf & (1u << n)) != 0)
                {
                    interrupting = true;
                }
            }
            IRQ.Set(interrupting);
        }

        private readonly uint[] icr = new uint[32];
        private uint pdor, pddr, pidr, external, isf, level;
    }
}
