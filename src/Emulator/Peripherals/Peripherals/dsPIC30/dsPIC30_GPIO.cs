//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.dsPIC30
{
    /// <summary>
    /// dsPIC30F I/O port: TRISx, PORTx, LATx (register at TRISx). GPIO inputs 0-15 are the pins
    /// as driven from outside; outputs 0-15 follow LATx while the pin is an output (TRIS = 0).
    /// PORTx reads the pin: LATx for outputs, the external level for inputs (or the CN pull-up,
    /// or <c>idleLevel</c>, while nothing drives it). <c>cnMap</c> ("pin:cn,...") routes input
    /// changes to the change-notification controller.
    /// </summary>
    public class dsPIC30_GPIOPort : dsPIC30_Sfr, INumberedGPIOOutput, IGPIOReceiver
    {
        public dsPIC30_GPIOPort(IMachine machine, ushort implementedPins = 0xFFFF, dsPIC30_ChangeNotification changeNotification = null,
            string cnMap = "", bool idleLevel = false) : base(machine, 6)
        {
            this.implemented = implementedPins;
            this.cn = changeNotification;
            this.idleLevel = idleLevel;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 16; i++)
            {
                c[i] = new GPIO();
                cnOf[i] = -1;
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(c);
            foreach(var pair in (cnMap ?? "").Split(new[] { ',', ' ' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var kv = pair.Split(':');
                cnOf[int.Parse(kv[0])] = int.Parse(kv[1]);
            }
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        /// <summary>Pin levels as the MCU sees them (PORTx).</summary>
        public ushort Pins => PortValue();

        public override void Reset()
        {
            tris = implemented;
            lat = 0;
            Array.Clear(external, 0, 16);
            Array.Clear(driven, 0, 16);
            UpdateOutputs();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number > 15)
            {
                return;
            }
            var before = PinLevel(number);
            external[number] = value;
            driven[number] = true;
            var after = PinLevel(number);
            if(before != after && cnOf[number] >= 0 && Bit(tris, number))
            {
                cn?.PinChanged(cnOf[number]);
            }
        }

        protected override ushort Read(long offset)
        {
            switch(offset)
            {
            case 0: return tris;
            case 2: return PortValue();
            case 4: return lat;
            default: return 0;
            }
        }

        protected override void Write(long offset, ushort value, ushort mask)
        {
            switch(offset)
            {
            case 0: tris = (ushort)(Merge(tris, value, mask) & implemented | ~implemented & 0); break;
            case 2:
            case 4: lat = (ushort)(Merge(lat, value, mask) & implemented); break;
            }
            UpdateOutputs();
        }

        private bool PinLevel(int pin)
        {
            if(!Bit(tris, pin))
            {
                return Bit(lat, pin);
            }
            if(driven[pin])
            {
                return external[pin];
            }
            return (cnOf[pin] >= 0 && cn != null && cn.PullUp(cnOf[pin])) || idleLevel;
        }

        private ushort PortValue()
        {
            ushort v = 0;
            for(var i = 0; i < 16; i++)
            {
                if(Bit(implemented, i) && PinLevel(i))
                {
                    v |= (ushort)(1 << i);
                }
            }
            return v;
        }

        private void UpdateOutputs()
        {
            for(var i = 0; i < 16; i++)
            {
                var output = Bit(implemented, i) && !Bit(tris, i);
                var level = output && Bit(lat, i);
                if(Connections[i].IsSet != level)
                {
                    Connections[i].Set(level);
                }
            }
        }

        private ushort tris, lat;
        private readonly ushort implemented;
        private readonly bool idleLevel;
        private readonly bool[] external = new bool[16];
        private readonly bool[] driven = new bool[16];
        private readonly int[] cnOf = new int[16];
        private readonly dsPIC30_ChangeNotification cn;
    }

    /// <summary>
    /// dsPIC30F change notification at 0x00C0: CNEN1/CNEN2 (enables of CN0-CN23), CNPU1/CNPU2
    /// (pull-ups). Ports report input changes with <see cref="PinChanged"/>; an enabled change
    /// raises IRQ (CN interrupt).
    /// </summary>
    public class dsPIC30_ChangeNotification : dsPIC30_Sfr
    {
        public dsPIC30_ChangeNotification(IMachine machine) : base(machine, 8)
        {
            IRQ = new GPIO();
            Reset();
        }

        public GPIO IRQ { get; }

        public override void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
        }

        public void PinChanged(int cn)
        {
            if(cn >= 0 && cn < 32 && (regs[cn / 16] & (1 << (cn % 16))) != 0)
            {
                IRQ.Blink();
            }
        }

        public bool PullUp(int cn) => cn >= 0 && cn < 32 && (regs[2 + cn / 16] & (1 << (cn % 16))) != 0;

        protected override ushort Read(long offset) => offset < 8 ? regs[offset / 2] : (ushort)0;

        protected override void Write(long offset, ushort value, ushort mask)
        {
            if(offset < 8)
            {
                regs[offset / 2] = Merge(regs[offset / 2], value, mask);
            }
        }

        private readonly ushort[] regs = new ushort[4];
    }
}
