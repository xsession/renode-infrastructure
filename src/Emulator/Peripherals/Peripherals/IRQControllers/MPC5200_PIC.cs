//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Miscellaneous;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.IRQControllers
{
    // MPC5200/MPC5200B interrupt controller (MBAR + 0x500).
    //
    // Input lines are numbered like the device tree's interrupt specifier: level1 * 32 + level2,
    // where level1 is 0 = critical, 1 = main, 2 = peripheral (3 = BestComm tasks, which arrive
    // through the BestComm model on peripheral 0). For example <2 3 0> (PSC3) is input 67 and
    // <1 9 0> (GPT0) is input 41. External pins: IRQ0 is critical 0, IRQ1..IRQ3 are main 1..3.
    //
    // Model limits: priorities are stored but pending sources of one class are encoded
    // lowest-number-first, and the high/medium priority peripheral boost is not modelled.
    [GPIO(NumberOfInputs = 128)]
    public sealed class MPC5200_PIC : MPC5200_RegisterBlock, IGPIOReceiver
    {
        public MPC5200_PIC(IMachine machine) : base(machine, 0x80)
        {
            IRQ = new GPIO();
            CriticalIRQ = new GPIO();
            Reset();
        }

        public override void Reset()
        {
            lock(sync)
            {
                perMask = 0xFFFFFFFF;
                mainMask = 0x0001FFFF;
                ctrl = 0;
                perPri1 = perPri2 = perPri3 = mainPri1 = mainPri2 = 0;
                lines = new bool[128];
                externalLatch = 0;
                Update();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= lines.Length)
            {
                this.Log(LogLevel.Warning, "Interrupt input {0} out of range", number);
                return;
            }
            lock(sync)
            {
                var external = ExternalIndex(number);
                if(external >= 0 && lines[number] != value)
                {
                    var type = ExternalType(external);
                    if((type == 1 && value) || (type == 2 && !value))
                    {
                        externalLatch |= 1u << external;
                    }
                }
                lines[number] = value;
                Update();
            }
        }

        public GPIO IRQ { get; }

        // Critical interrupts are routed here when the CEb bit of the control register is 0.
        // Linux and U-Boot set CEb, which sends them to IRQ instead.
        public GPIO CriticalIRQ { get; }

        protected override uint ReadRegister(long offset, uint mask)
        {
            lock(sync)
            {
                switch((Registers)offset)
                {
                case Registers.PeripheralMask: return perMask;
                case Registers.PeripheralPriority1: return perPri1;
                case Registers.PeripheralPriority2: return perPri2;
                case Registers.PeripheralPriority3: return perPri3;
                case Registers.Control: return ctrl & ~0x0F000000u;
                case Registers.MainMask: return mainMask;
                case Registers.MainPriority1: return mainPri1;
                case Registers.MainPriority2: return mainPri2;
                case Registers.EncodedStatus: return EncodedStatus();
                case Registers.CriticalStatus: return StatusBits(0, 4, l2 => 3 - l2);
                case Registers.MainStatus: return StatusBits(1, 17, l2 => 16 - l2);
                case Registers.PeripheralStatus: return StatusBits(2, 24, l2 => 31 - l2);
                case Registers.PeripheralError: return 0;
                default:
                    this.LogUnhandledRead(offset);
                    return 0;
                }
            }
        }

        protected override void WriteRegister(long offset, uint value, uint mask)
        {
            lock(sync)
            {
                switch((Registers)offset)
                {
                case Registers.PeripheralMask: perMask = Merge(perMask, value, mask); break;
                case Registers.PeripheralPriority1: perPri1 = Merge(perPri1, value, mask); break;
                case Registers.PeripheralPriority2: perPri2 = Merge(perPri2, value, mask); break;
                case Registers.PeripheralPriority3: perPri3 = Merge(perPri3, value, mask); break;
                case Registers.Control:
                    // bits 27..24 clear the edge latches of IRQ0..IRQ3 and read back as 0
                    for(var irq = 0; irq < 4; irq++)
                    {
                        if((value & mask & (1u << (27 - irq))) != 0)
                        {
                            externalLatch &= ~(1u << irq);
                        }
                    }
                    ctrl = Merge(ctrl, value, mask) & ~0x0F000000u;
                    break;
                case Registers.MainMask: mainMask = Merge(mainMask, value, mask); break;
                case Registers.MainPriority1: mainPri1 = Merge(mainPri1, value, mask); break;
                case Registers.MainPriority2: mainPri2 = Merge(mainPri2, value, mask); break;
                case Registers.EncodedStatus:
                case Registers.CriticalStatus:
                case Registers.MainStatus:
                case Registers.PeripheralStatus:
                case Registers.PeripheralError:
                    break;
                default:
                    this.LogUnhandledWrite(offset, value);
                    break;
                }
                Update();
            }
        }

        // index of IRQ0..IRQ3 for an input number, or -1
        private static int ExternalIndex(int number)
        {
            if(number == 0)
            {
                return 0;
            }
            if(number >= 33 && number <= 35)
            {
                return number - 32;
            }
            return -1;
        }

        private int ExternalType(int irq)
        {
            return (int)((ctrl >> (22 - 2 * irq)) & 3);
        }

        private bool IsPending(int level1, int level2)
        {
            var number = level1 * 32 + level2;
            var external = ExternalIndex(number);
            if(external >= 0)
            {
                var enabled = (ctrl & (1u << 12)) != 0 && (ctrl & (1u << (11 - external))) != 0;
                if(!enabled)
                {
                    return false;
                }
                switch(ExternalType(external))
                {
                case 0: return lines[number];
                case 3: return !lines[number];
                default: return (externalLatch & (1u << external)) != 0;
                }
            }
            return lines[number];
        }

        private bool IsUnmasked(int level1, int level2)
        {
            switch(level1)
            {
            case 0: return true;
            case 1: return (mainMask & (1u << (16 - level2))) == 0;
            case 2: return (perMask & (1u << (31 - level2))) == 0;
            default: return false;
            }
        }

        private int FirstActive(int level1, int count)
        {
            for(var level2 = 0; level2 < count; level2++)
            {
                if(IsPending(level1, level2) && IsUnmasked(level1, level2))
                {
                    return level2;
                }
            }
            return -1;
        }

        private uint EncodedStatus()
        {
            var result = 0u;
            var peripheral = FirstActive(2, 24);
            if(peripheral >= 0)
            {
                result |= 0x20000000u | ((uint)peripheral << 24);
            }
            var main = FirstActive(1, 17);
            if(main >= 0)
            {
                result |= 0x00200000u | ((uint)main << 16);
            }
            var critical = FirstActive(0, 4);
            if(critical >= 0)
            {
                result |= 0x00000400u | ((uint)critical << 8);
            }
            return result;
        }

        private uint StatusBits(int level1, int count, System.Func<int, int> bit)
        {
            var result = 0u;
            for(var level2 = 0; level2 < count; level2++)
            {
                if(IsPending(level1, level2))
                {
                    result |= 1u << bit(level2);
                }
            }
            return result;
        }

        private void Update()
        {
            var critical = FirstActive(0, 4) >= 0;
            var normal = FirstActive(1, 17) >= 0 || FirstActive(2, 24) >= 0;
            var criticalToNormal = (ctrl & 1) != 0;
            IRQ.Set(normal || (critical && criticalToNormal));
            CriticalIRQ.Set(critical && !criticalToNormal);
        }

        private uint perMask, mainMask, ctrl;
        private uint perPri1, perPri2, perPri3, mainPri1, mainPri2;
        private uint externalLatch;
        private bool[] lines = new bool[128];
        private readonly object sync = new object();

        private enum Registers
        {
            PeripheralMask = 0x00,
            PeripheralPriority1 = 0x04,
            PeripheralPriority2 = 0x08,
            PeripheralPriority3 = 0x0C,
            Control = 0x10,
            MainMask = 0x14,
            MainPriority1 = 0x18,
            MainPriority2 = 0x1C,
            EncodedStatus = 0x24,
            CriticalStatus = 0x28,
            MainStatus = 0x2C,
            PeripheralStatus = 0x30,
            PeripheralError = 0x38,
        }
    }
}
