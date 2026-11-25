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
    /// dsPIC30F I/O port: TRISx, PORTx, LATx (register at TRISx).
    ///
    /// GPIO inputs 0-15: the pins as driven from outside. Inputs 16-31: a peripheral output on
    /// pin n-16 (output compare, ...): once driven it overrides TRIS and LAT for that pin.
    /// Outputs 0-15: the pin level while the MCU drives it (TRIS = 0 or a peripheral output).
    /// Outputs 16-31, 32-47, 48-63 and 64-79 mirror every pin's level (four banks), so up to four
    /// peripheral inputs on one pin (INTx, ICx, TxCK, ADC trigger, OC faults) can be wired from the
    /// platform: `[16+n] -> intc@64`.
    /// PORTx reads the pin: the driven level, the external level for inputs (or the CN pull-up, or
    /// <c>idleLevel</c>, while nothing drives it); pins that <c>analog</c> (the ADC's ADPCFG) has
    /// configured analog read 0. <c>cnMap</c> ("pin:cn,...") routes input changes to the
    /// change-notification controller.
    /// </summary>
    public class dsPIC30_GPIOPort : dsPIC30_Sfr, INumberedGPIOOutput, IGPIOReceiver
    {
        public dsPIC30_GPIOPort(IMachine machine, ushort implementedPins = 0xFFFF, dsPIC30_ChangeNotification changeNotification = null,
            string cnMap = "", bool idleLevel = false, dsPIC30_ADC12 analog = null) : base(machine, 6)
        {
            this.implemented = implementedPins;
            this.cn = changeNotification;
            this.idleLevel = idleLevel;
            this.analog = analog;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 80; i++)
            {
                c[i] = new GPIO();
            }
            for(var i = 0; i < 16; i++)
            {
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
            Array.Clear(peripheral, 0, 16);
            Array.Clear(peripheralLevel, 0, 16);
            lastLevel = lastDrive = lastMirror = 0;
            foreach(var c in Connections.Values)
            {
                c.Unset();
            }
            UpdateOutputs();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number >= 16 && number < 32)
            {
                var p = number - 16;
                peripheral[p] = true;
                peripheralLevel[p] = value;
                UpdateOutputs();
                return;
            }
            if(number < 0 || number > 15)
            {
                return;
            }
            var before = PinLevel(number);
            external[number] = value;
            driven[number] = true;
            var after = PinLevel(number);
            if(before != after && cnOf[number] >= 0 && Bit(tris, number) && !peripheral[number])
            {
                cn?.PinChanged(cnOf[number]);
            }
            UpdateMirror(number);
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
            if(peripheral[pin])
            {
                return peripheralLevel[pin];
            }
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
            var analogPins = analog == null ? (ushort)0 : (ushort)~analog.AnalogPins();
            for(var i = 0; i < 16; i++)
            {
                if(Bit(implemented, i) && PinLevel(i) && !Bit(analogPins, i))
                {
                    v |= (ushort)(1 << i);
                }
            }
            return v;
        }

        // Recompute only the pins whose level or drive changed (bit-banged chain clocks write the
        // port millions of times per second).
        private void UpdateOutputs()
        {
            ushort drive = 0, level = 0, mirror = 0;
            for(var i = 0; i < 16; i++)
            {
                if(!Bit(implemented, i))
                {
                    continue;
                }
                var l = PinLevel(i);
                if(l)
                {
                    mirror |= (ushort)(1 << i);
                }
                if(!Bit(tris, i) || peripheral[i])
                {
                    drive |= (ushort)(1 << i);
                    if(l)
                    {
                        level |= (ushort)(1 << i);
                    }
                }
            }
            var changedOut = (ushort)((level ^ lastLevel) | (drive ^ lastDrive));
            var changedMirror = (ushort)(mirror ^ lastMirror);
            lastLevel = level;
            lastDrive = drive;
            lastMirror = mirror;
            for(var i = 0; i < 16 && (changedOut | changedMirror) != 0; i++)
            {
                var bit = (ushort)(1 << i);
                if((changedOut & bit) != 0)
                {
                    Connections[i].Set((level & bit) != 0);
                }
                if((changedMirror & bit) != 0)
                {
                    var l = (mirror & bit) != 0;
                    Connections[16 + i].Set(l);
                    Connections[32 + i].Set(l);
                    Connections[48 + i].Set(l);
                    Connections[64 + i].Set(l);
                }
            }
        }

        private void UpdateMirror(int pin)
        {
            UpdateOutputs();
        }

        private ushort tris, lat;
        private ushort lastLevel, lastDrive, lastMirror;
        private readonly ushort implemented;
        private readonly bool idleLevel;
        private readonly bool[] external = new bool[16];
        private readonly bool[] driven = new bool[16];
        private readonly bool[] peripheral = new bool[16];
        private readonly bool[] peripheralLevel = new bool[16];
        private readonly dsPIC30_ADC12 analog;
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
