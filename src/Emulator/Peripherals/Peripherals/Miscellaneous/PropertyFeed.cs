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
    /// A target is a peripheral path, a dot and a property name, optionally "*scale". It can also name a method with
    /// its leading arguments, which is called with them and the value: "sysbus.adc0.SetChannelVoltage(2)" calls
    /// SetChannelVoltage(2, value) (for models that take inputs through a method, like the MSPM0 ADC's channel
    /// voltages). Reading a slot returns the last value written.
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
                string[] arguments = null;
                var open = text.IndexOf('(');
                if(open > 0 && text.EndsWith(")"))
                {
                    arguments = text.Substring(open + 1, text.Length - open - 2)
                        .Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries)
                        .SelectMany(a => a.Split(new[] { ':' }, StringSplitOptions.RemoveEmptyEntries)).ToArray();
                    text = text.Substring(0, open).Trim();
                }
                var dot = text.LastIndexOf('.');
                if(dot <= 0)
                {
                    throw new ConstructionException($"feed target {t}: expected <peripheral path>.<property> or .<method>(<args>)");
                }
                return new Target { Path = text.Substring(0, dot), Name = text.Substring(dot + 1), Scale = scale, Arguments = arguments };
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
            if(target.Property == null && target.Method == null && !Resolve(target))
            {
                return;
            }
            var number = BitConverter.ToSingle(BitConverter.GetBytes(value), 0) * target.Scale;
            try
            {
                if(target.Method != null)
                {
                    var parameters = target.Method.GetParameters();
                    var call = new object[parameters.Length];
                    for(var i = 0; i < target.Arguments.Length; i++)
                    {
                        call[i] = Convert.ChangeType(double.Parse(target.Arguments[i], System.Globalization.CultureInfo.InvariantCulture),
                                                     parameters[i].ParameterType);
                    }
                    call[parameters.Length - 1] = Convert.ChangeType(number, parameters[parameters.Length - 1].ParameterType);
                    target.Method.Invoke(target.Owner, call);
                    return;
                }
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
            if(target.Arguments != null)
            {
                var method = owner.GetType().GetMethods(BindingFlags.Public | BindingFlags.Instance)
                    .FirstOrDefault(m => m.Name == target.Name && m.GetParameters().Length == target.Arguments.Length + 1);
                if(method == null)
                {
                    this.Log(LogLevel.Warning, "feed target {0}: no method {1} with {2} parameters", target.Path, target.Name,
                             target.Arguments.Length + 1);
                    return false;
                }
                target.Owner = owner;
                target.Method = method;
                return true;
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
            public MethodInfo Method;
            public string[] Arguments;
        }
    }
}
