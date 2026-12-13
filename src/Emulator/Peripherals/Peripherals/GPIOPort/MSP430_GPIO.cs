//
// Copyright (c) Antmicro
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
// MSP430 GPIO Port (8-bit port).
// Registers per port: PxIN(0x00), PxOUT(0x01), PxDIR(0x02), PxIFG(0x03),
//                     PxIES(0x04), PxIE(0x05), PxSEL(0x06), PxREN(0x07).
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    public class MSP430_GPIO : BaseGPIOPort, IBytePeripheral, IKnownSize
    {
        public MSP430_GPIO(IMachine machine, int numberOfPins = 8, bool interrupts = true) : base(machine, numberOfPins)
        {
            this.interrupts = interrupts;       // without them (P3-P6 of the F1xx-F4xx) the port has only IN, OUT, DIR and SEL
            IRQ = new GPIO();
            Reset();
        }

        public byte ReadByte(long offset)
        {
            offset = Register(offset);
            switch(offset)
            {
                case 0x00: return (byte)((pxIn & ~pxDir) | (pxOut & pxDir));      // an output pin reads its own level
                case 0x01: return pxOut;
                case 0x02: return pxDir;
                case 0x03: return pxIfg;
                case 0x04: return pxIes;
                case 0x05: return pxIe;
                case 0x06: return pxSel;
                case 0x07: return pxRen;
            }
            this.Log(LogLevel.Warning, "MSP430_GPIO: Read 0x{0:X}", offset);
            return 0;
        }

        public void WriteByte(long offset, byte value)
        {
            offset = Register(offset);
            switch(offset)
            {
                case 0x00: return; // PxIN is read-only
                case 0x01:
                    pxOut = value;
                    UpdateOutputPins();
                    return;
                case 0x02: pxDir = value; UpdateOutputPins(); return;
                case 0x03: pxIfg = value; UpdateInterrupt(); return;
                case 0x04: pxIes = value; return;
                case 0x05: pxIe = value; UpdateInterrupt(); return;
                case 0x06: pxSel = value; return;
                case 0x07: pxRen = value; return;
            }
        }

        public override void OnGPIO(int pin, bool state)
        {
            if(!CheckPinNumber(pin))
            {
                return;
            }
            base.OnGPIO(pin, state);
            byte mask = (byte)(1 << pin);
            bool oldState = (pxIn & mask) != 0;
            if(state)
                pxIn |= mask;
            else
                pxIn &= (byte)~mask;

            // Edge detection
            if(interrupts && (pxSel & mask) == 0)
            {
                bool risingEdge = !oldState && state;
                bool fallingEdge = oldState && !state;
                bool iesHigh = (pxIes & mask) != 0; // 1 = falling edge

                if((iesHigh && fallingEdge) || (!iesHigh && risingEdge))
                {
                    pxIfg |= mask;
                    UpdateInterrupt();
                }
            }
        }

        public override void Reset()
        {
            base.Reset();
            pxIn = 0; pxOut = 0; pxDir = 0;
            pxIfg = 0; pxIes = 0; pxIe = 0;
            pxSel = 0; pxRen = 0;
            UpdateInterrupt();
        }

        public long Size => interrupts ? 0x08 : 0x04;
        public GPIO IRQ { get; }

        private long Register(long offset) => interrupts || offset != 0x03 ? offset : 0x06;

        // The flag is set whether or not the pin's interrupt is enabled, and stays until the program clears it.
        private void UpdateInterrupt()
        {
            IRQ.Set((pxIfg & pxIe) != 0);
        }

        private void UpdateOutputPins()
        {
            for(int i = 0; i < NumberOfConnections; i++)
            {
                byte mask = (byte)(1 << i);
                if((pxDir & mask) != 0) // output direction
                {
                    bool val = (pxOut & mask) != 0;
                    Connections[i].Set(val);
                }
            }
        }

        private readonly bool interrupts;
        private byte pxIn, pxOut, pxDir;
        private byte pxIfg, pxIes, pxIe;
        private byte pxSel, pxRen;
    }
}
