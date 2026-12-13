//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.AVR;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.PIC
{
    /// <summary>
    /// A port of a PIC: PORTx (GPIO), TRISx, LATx, ANSELx, WPUx, IOCxP/N/F as far as the chip has them. The GPIO outputs and
    /// inputs are those of <see cref="AVR_Port"/>: output n is the level the chip drives, output 8+n goes low only while
    /// the chip pulls the pin low, input n sets the level from outside and input 8+n lets go of the pin.
    /// </summary>
    public class PIC_Port : AVR_Port
    {
        /// <param name="letter">"A" to "J"; "GPIO" for the port of the small parts.</param>
        /// <param name="inputOnly">Mask of pins without an output driver (MCLR).</param>
        /// <param name="openDrain">Mask of pins that can only pull low (RA4).</param>
        /// <param name="analog">Analog channels of the pins: "0:0 1:1 2:2 3:3 5:4" (pin:channel).</param>
        /// <param name="interrupts">External interrupt pins, "0:INT0 1:INT1", or "2:INT".</param>
        /// <param name="changeMask">Pins that raise the port change interrupt.</param>
        public PIC_Port(IMachine machine, PIC_DataSpace dataspace, string letter, int width = 8, int inputOnly = 0, int openDrain = 0, string analog = "",
                        string interrupts = "", int changeMask = 0) : base(machine, width)
        {
            sfr = dataspace;
            this.inputOnly = inputOnly;
            this.openDrain = openDrain;
            this.changeMask = changeMask;
            var small = letter == "GPIO";
            portRegister = sfr.Register(small ? "GPIO" : "PORT" + letter) ?? throw new Exceptions.ConstructionException($"The chip has no port {letter}");
            tris = sfr.Register("TRIS" + letter, small ? "TRISIO" : "-");
            lat = sfr.Register("LAT" + letter);
            ansel = sfr.Register("ANSEL" + letter);
            wpu = sfr.Register("WPU" + letter, small ? "WPU" : "-");
            iocP = sfr.Register("IOC" + letter + "P");
            iocN = sfr.Register("IOC" + letter + "N");
            iocF = sfr.Register("IOC" + letter + "F");
            ioc = small ? sfr.Register("IOC") : sfr.Register("IOC" + letter);
            pullUpsOff = sfr.Field("nRBPU", "nGPPU", "nWPUEN");
            baselineWakeOff = sfr.Field("OPTION_REG.nGPWU", "OPTION.nGPWU");
            changeFlag = sfr.Field("IOCIF", "RBIF", "GPIF");
            foreach(var item in analog.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var p = item.Split(':');
                channels[int.Parse(p[0])] = int.Parse(p[1]);
            }
            foreach(var item in interrupts.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries))
            {
                var p = item.Split(':');
                var n = p[1].Substring(3);
                externals[int.Parse(p[0])] = (sfr.Field(p[1] + "IF", p[1] + "F", n == "0" || n == "" ? "INTF" : "-"), sfr.Field("INTEDG" + n, n == "" ? "INTEDG0" : "-"));
            }
            portRegister.Reading = () =>
            {
                var levels = Levels();
                lastRead = levels;
                return DigitalLevels(levels);
            };
            portRegister.Written = (o, v) =>
            {
                port = v;
                if(lat != null)
                {
                    lat.Value = (byte)(v & lat.Implemented);
                }
                lastRead = Levels();
                Update();
            };
            if(lat != null)
            {
                lat.Written = (o, v) =>
                {
                    port = v;
                    Update();
                };
            }
            if(tris != null)
            {
                tris.Written = (o, v) => SetDirections();
            }
            foreach(var r in new[] { ansel, wpu, pullUpsOff.Register }.Where(r => r != null))
            {
                r.Written += (o, v) => Update();
            }
            if(iocF != null)
            {
                iocF.Written = (o, v) => UpdateChangeFlag();
                changeFlag.Register.Written += (o, v) => UpdateChangeFlag();
            }
            PinChanged += OnPinChanged;
            sfr.WasReset += OnChipReset;
            sfr.AddPort(letter, this);
            OnChipReset();
        }

        /// <summary>How the chip selects analog pins that have no ANSELx register: the mask of analog channels.</summary>
        internal Func<int> AnalogChannels { get; set; }

        internal void Refresh() => Update();

        public bool IsAnalog(int pin)
        {
            return channels.TryGetValue(pin, out var channel) && (ansel != null ? (ansel.Value & 1 << pin) != 0 : AnalogChannels != null && (AnalogChannels() & 1 << channel) != 0);
        }

        protected override bool? Drive(int i)
        {
            if((inputOnly & 1 << i) != 0)
            {
                return null;
            }
            var d = base.Drive(i);
            return d == true && (openDrain & 1 << i) != 0 ? null : d;
        }

        protected override bool PullUp(int i)
        {
            if(sfr == null || !pullUpsOff.Exists || pullUpsOff.IsSet || (ddr & 1 << i) != 0)
            {
                return false;
            }
            return wpu != null ? (wpu.Value & 1 << i) != 0 : portRegister.Name == "PORTB" || (portRegister.Name == "GPIO" && (changeMask & 1 << i) != 0);
        }

        private byte DigitalLevels(byte levels)
        {
            foreach(var pin in channels.Keys)
            {
                if(IsAnalog(pin))
                {
                    levels &= (byte)~(1 << pin);
                }
            }
            return levels;
        }

        private void SetDirections()
        {
            ddr = (byte)(~(tris?.Value ?? 0xFF) & 0xFF);
            Update();
        }

        private void OnChipReset()
        {
            // the levels that others drive stay
            port = 0;
            ddr = 0;
            SetDirections();
            lastRead = Levels();
        }

        public override void Reset()
        {
            // reached on machine reset: pins are released, what drives them from outside stays
            if(sfr == null)
            {
                base.Reset();       // from the constructor of the base class
                return;
            }
            OnChipReset();
        }

        private void OnPinChanged(int pin, bool level)
        {
            if(externals.TryGetValue(pin, out var ext) && ext.Item1.Exists && level == ext.Item2.IsSet)
            {
                sfr.Raise(ext.Item1);
            }
            if(iocF != null)
            {
                if(((level ? iocP : iocN)?.Value & 1 << pin) != 0)
                {
                    iocF.Value |= (byte)(1 << pin);
                    UpdateChangeFlag();
                }
            }
            else if((changeMask & 1 << pin) != 0 && (ddr & 1 << pin) == 0 && (ioc == null || (ioc.Value & 1 << pin) != 0))
            {
                if(changeFlag.Exists)
                {
                    if(level != ((lastRead & 1 << pin) != 0))
                    {
                        sfr.Raise(changeFlag);
                    }
                }
                else if(baselineWakeOff.Exists && !baselineWakeOff.IsSet)
                {
                    sfr.WakeOnPin();
                }
            }
        }

        private void UpdateChangeFlag()
        {
            changeFlag.Value = iocF.Value != 0 ? 1 : 0;
            sfr.UpdateInterrupts();
        }

        private readonly PIC_DataSpace sfr;
        private readonly int inputOnly, openDrain, changeMask;
        private readonly PICRegister portRegister, tris, lat, ansel, wpu, iocP, iocN, iocF, ioc;
        private readonly PICField pullUpsOff, baselineWakeOff, changeFlag;
        private readonly Dictionary<int, int> channels = new Dictionary<int, int>();
        private readonly Dictionary<int, (PICField, PICField)> externals = new Dictionary<int, (PICField, PICField)>();
        private byte lastRead;
    }
}
