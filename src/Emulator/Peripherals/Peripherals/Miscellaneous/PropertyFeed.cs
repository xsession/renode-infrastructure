//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;
using System.Reflection;

using Antmicro.Renode.Core;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    /// <summary>
    /// Sets properties of other peripherals from the system bus: slot i (offset 4 i) takes a float32 and writes it,
    /// times its scale, to the i-th target. It is how a co-simulation front end, which reaches Renode through the
    /// External Control API's bus access, gives sensor models their physical values (temperature, acceleration,
    /// field...). It is not hardware; place it at an address the platform does not use.
    /// <code>
    /// feed: Miscellaneous.PropertyFeed @ sysbus 0xF0800000
    ///     targets: "sysbus.i2c1.hts221.Temperature, sysbus.i2c1.hts221.Humidity, sysbus.i2c1.lps22hb.Pressure*0.01"
    /// </code>
    /// A target is a peripheral path, a dot and a property name, optionally "*scale". Reading a slot returns the
    /// last value written.
    /// </summary>
    public class PropertyFeed : IDoubleWordPeripheral, IKnownSize
    {
        public PropertyFeed(IMachine machine, string targets)
        {
            this.machine = machine;
            this.targets = targets.Split(new[] { ',', ';' }, StringSplitOptions.RemoveEmptyEntries).Select(t =>
            {
                var text = t.Trim();
                var scale = 1.0;
                var star = text.IndexOf('*');
                if(star > 0)
                {
                    scale = double.Parse(text.Substring(star + 1), System.Globalization.CultureInfo.InvariantCulture);
                    text = text.Substring(0, star).Trim();
                }
                var dot = text.LastIndexOf('.');
                if(dot <= 0)
                {
                    throw new ConstructionException($"feed target {t}: expected <peripheral path>.<property>");
                }
                return new Target { Path = text.Substring(0, dot), Name = text.Substring(dot + 1), Scale = scale };
            }).ToArray();
            values = new uint[this.targets.Length];
        }

        public void Reset()
        {
            Array.Clear(values, 0, values.Length);
        }

        public uint ReadDoubleWord(long offset)
        {
            var slot = offset / 4;
            return slot < values.Length ? values[slot] : 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            var slot = offset / 4;
            if(slot >= values.Length)
            {
                return;
            }
            values[slot] = value;
            var target = targets[slot];
            if(target.Property == null && !Resolve(target))
            {
                return;
            }
            var number = BitConverter.ToSingle(BitConverter.GetBytes(value), 0) * target.Scale;
            try
            {
                target.Property.SetValue(target.Owner, Convert.ChangeType(number, target.Property.PropertyType), null);
            }
            catch(Exception e)
            {
                this.Log(LogLevel.Warning, "{0}.{1} = {2}: {3}", target.Path, target.Name, number, e.Message);
            }
        }

        public long Size => 4 * Math.Max(1, targets.Length);

        private bool Resolve(Target target)
        {
            if(!machine.TryGetByName(target.Path, out IPeripheral owner))
            {
                this.Log(LogLevel.Warning, "feed target {0}: no such peripheral", target.Path);
                return false;
            }
            var property = owner.GetType().GetProperty(target.Name, BindingFlags.Public | BindingFlags.Instance);
            if(property == null || !property.CanWrite)
            {
                this.Log(LogLevel.Warning, "feed target {0}: no writable property {1}", target.Path, target.Name);
                return false;
            }
            target.Owner = owner;
            target.Property = property;
            return true;
        }

        private readonly IMachine machine;
        private readonly Target[] targets;
        private readonly uint[] values;

        private class Target
        {
            public string Path;
            public string Name;
            public double Scale;
            public IPeripheral Owner;
            public PropertyInfo Property;
        }
    }
}
