//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// The Linux side of the Arduino UNO Q as the MCU sees it: the arduino-router at the other end of the MCU's
    /// router UART (LPUART1), speaking msgpack-RPC ([0, id, method, params] requests, [1, id, error, result]
    /// responses, [2, method, params] notifications) with the Arduino_RouterBridge library.
    /// <list type="bullet">
    /// <item>Router methods: $/reset, $/version (<see cref="Version"/>), $/register (methods the sketch
    /// provides, see <see cref="Provided"/>), $/setMaxMsgSize.</item>
    /// <item>Monitor (Serial on the UNO Q): mon/connected, mon/write (text collected in <see cref="Output"/>), mon/read
    /// (bytes given with <see cref="Write"/>), mon/reset.</item>
    /// <item>Other calls from the sketch (Bridge.call) are answered with the value given to <see cref="SetResponse"/>
    /// (true/false, integers, decimals or text), otherwise with a "method not found" error; <see cref="Calls"/> logs them.</item>
    /// <item><see cref="Call"/> invokes a method the sketch provides; the answer goes to <see cref="LastResult"/>.</item>
    /// </list>
    /// Bytes before a valid message (the "MCU starting RPC Bridge communication" banner) are skipped.
    /// </summary>
    public class ArduinoRouter : IPeripheral
    {
        public ArduinoRouter(IMachine machine, IUART uart)
        {
            this.uart = uart;
            uart.CharReceived += OnByte;
        }

        public void Reset()
        {
            buffer.Clear();
            output.Clear();
            input.Clear();
        }

        public string Version { get; set; } = "0.5.0";

        /// <summary>Text the sketch wrote to Monitor (Serial).</summary>
        public string Output => output.ToString();

        /// <summary>Methods the sketch registered with Bridge.provide, comma separated.</summary>
        public string Provided => string.Join(",", provided);

        /// <summary>Methods the sketch called (other than the router's and the monitor's), with their arguments.</summary>
        public string Calls => string.Join("\n", calls);

        public string LastResult { get; private set; } = "";

        /// <summary>Bytes the sketch can read from Monitor (Serial.read); "\n" escapes are expanded.</summary>
        public void Write(string text)
        {
            foreach(var b in Encoding.UTF8.GetBytes(text.Replace("\\n", "\n").Replace("\\r", "\r")))
            {
                input.Enqueue(b);
            }
        }

        public void ClearOutput() => output.Clear();

        /// <summary>Answer the sketch's calls of <paramref name="method"/> with <paramref name="value"/>.</summary>
        public void SetResponse(string method, string value)
        {
            responses[method] = Parse(value);
        }

        /// <summary>Call a method the sketch provides; <paramref name="arguments"/> is a comma-separated list.</summary>
        public void Call(string method, string arguments = "")
        {
            var args = string.IsNullOrEmpty(arguments) ? new List<object>() : arguments.Split(',').Select(a => Parse(a.Trim())).ToList();
            Send(new List<object> { 0L, (long)nextId++, method, args });
        }

        private static object Parse(string value)
        {
            if(value == "true" || value == "false")
            {
                return value == "true";
            }
            if(long.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out var l))
            {
                return l;
            }
            if(double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out var d))
            {
                return d;
            }
            return value;
        }

        private void OnByte(byte b)
        {
            buffer.Add(b);
            while(buffer.Count > 0)
            {
                // a message is a msgpack array of 3 or 4 elements whose first element is the type 0, 1 or 2
                if(!(buffer[0] == 0x93 || buffer[0] == 0x94))
                {
                    buffer.RemoveAt(0);
                    continue;
                }
                if(buffer.Count >= 2 && buffer[1] > 2)
                {
                    buffer.RemoveAt(0);
                    continue;
                }
                var pos = 0;
                object message;
                try
                {
                    message = Decode(buffer, ref pos);
                }
                catch(EndOfStreamException)
                {
                    return;     // incomplete: wait for more bytes
                }
                catch(InvalidDataException)
                {
                    buffer.RemoveAt(0);
                    continue;
                }
                buffer.RemoveRange(0, pos);
                Handle(message as List<object>);
            }
        }

        private void Handle(List<object> m)
        {
            if(m == null || m.Count < 3)
            {
                return;
            }
            var type = Convert.ToInt64(m[0]);
            if(type == 0 && m.Count == 4)
            {
                var id = m[1];
                var method = m[2] as string ?? "";
                var args = m[3] as List<object> ?? new List<object>();
                var (error, result) = Request(method, args);
                Send(new List<object> { 1L, id, error, result });
            }
            else if(type == 2)
            {
                var method = m[1] as string ?? "";
                var args = m[2] as List<object> ?? new List<object>();
                Request(method, args);
            }
            else if(type == 1 && m.Count == 4)
            {
                LastResult = m[2] != null ? "error: " + Show(m[2]) : Show(m[3]);
                this.Log(LogLevel.Info, "call result: {0}", LastResult);
            }
        }

        private (object, object) Request(string method, List<object> args)
        {
            switch(method)
            {
            case "$/reset":
                provided.Clear();
                return (null, true);
            case "$/version":
                return (null, Version);
            case "$/setMaxMsgSize":
                return (null, true);
            case "$/register":
                if(args.Count > 0)
                {
                    provided.Add(args[0] as string ?? Show(args[0]));
                }
                return (null, true);
            case "mon/connected":
                return (null, true);
            case "mon/reset":
                output.Clear();
                return (null, true);
            case "mon/write":
            {
                var text = args.Count > 0 ? args[0] : "";
                var s = text is byte[] bytes ? Encoding.UTF8.GetString(bytes) : text as string ?? Show(text);
                output.Append(s);
                return (null, (long)s.Length);
            }
            case "mon/read":
            {
                var n = args.Count > 0 ? Convert.ToInt64(args[0]) : 0;
                // MsgPack's arr_t<uint8_t> is the same type as bin_t<uint8_t>: the bytes go as msgpack bin
                var data = new List<byte>();
                while(data.Count < n && input.Count > 0)
                {
                    data.Add(input.Dequeue());
                }
                return (null, data.ToArray());
            }
            }
            calls.Add(method + "(" + string.Join(", ", args.Select(Show)) + ")");
            this.Log(LogLevel.Info, "sketch called {0}", calls[calls.Count - 1]);
            if(responses.TryGetValue(method, out var value))
            {
                return (null, value);
            }
            return (new List<object> { 1L, "method not found: " + method }, null);
        }

        private static string Show(object o)
        {
            switch(o)
            {
            case null: return "nil";
            case string s: return s;
            case bool b: return b ? "true" : "false";
            case byte[] bytes: return BitConverter.ToString(bytes);
            case List<object> l: return "[" + string.Join(", ", l.Select(Show)) + "]";
            case IFormattable f: return f.ToString(null, CultureInfo.InvariantCulture);
            default: return o.ToString();
            }
        }

        private void Send(object message)
        {
            var bytes = new List<byte>();
            Encode(message, bytes);
            foreach(var b in bytes)
            {
                uart.WriteChar(b);
            }
        }

        // ---- msgpack ----

        private static void Encode(object o, List<byte> b)
        {
            switch(o)
            {
            case null:
                b.Add(0xC0);
                break;
            case bool v:
                b.Add((byte)(v ? 0xC3 : 0xC2));
                break;
            case long v when v >= 0 && v < 128:
                b.Add((byte)v);
                break;
            case long v when v < 0 && v >= -32:
                b.Add((byte)(0xE0 | (v & 0x1F)));
                break;
            case long v when v >= 0 && v <= 0xFFFF:
                b.Add(0xCD);
                b.Add((byte)(v >> 8));
                b.Add((byte)v);
                break;
            case long v when v >= 0 && v <= 0xFFFFFFFF:
                b.Add(0xCE);
                for(var i = 3; i >= 0; i--)
                {
                    b.Add((byte)(v >> (8 * i)));
                }
                break;
            case long v:
                b.Add(0xD3);
                for(var i = 7; i >= 0; i--)
                {
                    b.Add((byte)(v >> (8 * i)));
                }
                break;
            case double v:
            {
                b.Add(0xCB);
                var raw = BitConverter.DoubleToInt64Bits(v);
                for(var i = 7; i >= 0; i--)
                {
                    b.Add((byte)(raw >> (8 * i)));
                }
                break;
            }
            case string s:
            {
                var bytes = Encoding.UTF8.GetBytes(s);
                if(bytes.Length < 32)
                {
                    b.Add((byte)(0xA0 | bytes.Length));
                }
                else if(bytes.Length < 256)
                {
                    b.Add(0xD9);
                    b.Add((byte)bytes.Length);
                }
                else
                {
                    b.Add(0xDA);
                    b.Add((byte)(bytes.Length >> 8));
                    b.Add((byte)bytes.Length);
                }
                b.AddRange(bytes);
                break;
            }
            case byte[] bytes:
                if(bytes.Length < 256)
                {
                    b.Add(0xC4);
                    b.Add((byte)bytes.Length);
                }
                else
                {
                    b.Add(0xC5);
                    b.Add((byte)(bytes.Length >> 8));
                    b.Add((byte)bytes.Length);
                }
                b.AddRange(bytes);
                break;
            case List<object> l:
                if(l.Count < 16)
                {
                    b.Add((byte)(0x90 | l.Count));
                }
                else
                {
                    b.Add(0xDC);
                    b.Add((byte)(l.Count >> 8));
                    b.Add((byte)l.Count);
                }
                foreach(var e in l)
                {
                    Encode(e, b);
                }
                break;
            default:
                Encode(Convert.ToInt64(o), b);
                break;
            }
        }

        private static byte Next(List<byte> b, ref int pos)
        {
            if(pos >= b.Count)
            {
                throw new EndOfStreamException();
            }
            return b[pos++];
        }

        private static ulong BigEndian(List<byte> b, ref int pos, int n)
        {
            ulong v = 0;
            for(var i = 0; i < n; i++)
            {
                v = v << 8 | Next(b, ref pos);
            }
            return v;
        }

        private static object Decode(List<byte> b, ref int pos)
        {
            var t = Next(b, ref pos);
            if(t <= 0x7F)
            {
                return (long)t;
            }
            if(t >= 0xE0)
            {
                return (long)(sbyte)t;
            }
            if((t & 0xF0) == 0x90)
            {
                return DecodeArray(b, ref pos, t & 0x0F);
            }
            if((t & 0xF0) == 0x80)
            {
                return DecodeMap(b, ref pos, t & 0x0F);
            }
            if((t & 0xE0) == 0xA0)
            {
                return DecodeString(b, ref pos, t & 0x1F);
            }
            switch(t)
            {
            case 0xC0: return null;
            case 0xC2: return false;
            case 0xC3: return true;
            case 0xC4: return DecodeBytes(b, ref pos, (int)BigEndian(b, ref pos, 1));
            case 0xC5: return DecodeBytes(b, ref pos, (int)BigEndian(b, ref pos, 2));
            case 0xC6: return DecodeBytes(b, ref pos, (int)BigEndian(b, ref pos, 4));
            case 0xCA: return (double)BitConverter.Int32BitsToSingle((int)BigEndian(b, ref pos, 4));
            case 0xCB: return BitConverter.Int64BitsToDouble((long)BigEndian(b, ref pos, 8));
            case 0xCC: return (long)BigEndian(b, ref pos, 1);
            case 0xCD: return (long)BigEndian(b, ref pos, 2);
            case 0xCE: return (long)BigEndian(b, ref pos, 4);
            case 0xCF: return (long)BigEndian(b, ref pos, 8);
            case 0xD0: return (long)(sbyte)BigEndian(b, ref pos, 1);
            case 0xD1: return (long)(short)BigEndian(b, ref pos, 2);
            case 0xD2: return (long)(int)BigEndian(b, ref pos, 4);
            case 0xD3: return (long)BigEndian(b, ref pos, 8);
            case 0xD9: return DecodeString(b, ref pos, (int)BigEndian(b, ref pos, 1));
            case 0xDA: return DecodeString(b, ref pos, (int)BigEndian(b, ref pos, 2));
            case 0xDB: return DecodeString(b, ref pos, (int)BigEndian(b, ref pos, 4));
            case 0xDC: return DecodeArray(b, ref pos, (int)BigEndian(b, ref pos, 2));
            case 0xDD: return DecodeArray(b, ref pos, (int)BigEndian(b, ref pos, 4));
            case 0xDE: return DecodeMap(b, ref pos, (int)BigEndian(b, ref pos, 2));
            case 0xDF: return DecodeMap(b, ref pos, (int)BigEndian(b, ref pos, 4));
            }
            throw new InvalidDataException();
        }

        private static List<object> DecodeArray(List<byte> b, ref int pos, int n)
        {
            var l = new List<object>();
            for(var i = 0; i < n; i++)
            {
                l.Add(Decode(b, ref pos));
            }
            return l;
        }

        private static List<object> DecodeMap(List<byte> b, ref int pos, int n)
        {
            var l = new List<object>();
            for(var i = 0; i < 2 * n; i++)
            {
                l.Add(Decode(b, ref pos));
            }
            return l;
        }

        private static string DecodeString(List<byte> b, ref int pos, int n)
        {
            return Encoding.UTF8.GetString(DecodeBytes(b, ref pos, n));
        }

        private static byte[] DecodeBytes(List<byte> b, ref int pos, int n)
        {
            if(pos + n > b.Count)
            {
                throw new EndOfStreamException();
            }
            var r = b.GetRange(pos, n).ToArray();
            pos += n;
            return r;
        }

        private readonly IUART uart;
        private readonly List<byte> buffer = new List<byte>();
        private readonly StringBuilder output = new StringBuilder();
        private readonly Queue<byte> input = new Queue<byte>();
        private readonly List<string> provided = new List<string>();
        private readonly List<string> calls = new List<string>();
        private readonly Dictionary<string, object> responses = new Dictionary<string, object>();
        private int nextId = 1;
    }
}
