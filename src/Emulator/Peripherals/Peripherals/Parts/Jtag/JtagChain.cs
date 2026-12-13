//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Parts.Jtag
{
    /// <summary>
    /// A JTAG connector with the devices of its scan chain, which real programming tools reach over the network:
    /// Xilinx Virtual Cable (openFPGALoader --cable xvc-client, Vivado) and OpenOCD's remote bitbang, both on the same
    /// port (the first byte tells them apart). The socket listens on this computer only. Device 0 is the first after
    /// TDI, as openFPGALoader counts with --index-chain. Let the emulation run while a tool is connected: the flash
    /// chips need time to program and erase.
    /// </summary>
    public class JtagChain : SimpleContainer<JtagDevice>
    {
        public JtagChain(IMachine machine, int port = 0) : base(machine)
        {
            if(port != 0)
            {
                Listen(port);
            }
        }

        public override void Reset()
        {
            lock(sync)
            {
                state = State.Reset;
                current = Taps;
                foreach(var tap in current)
                {
                    tap.Reset();
                }
            }
        }

        /// <summary>The state of the test access port, for a look from the monitor.</summary>
        public string PortState => state.ToString();

        public long Clocks { get; private set; }

        public int Port => ((IPEndPoint)listener?.LocalEndpoint)?.Port ?? 0;

        /// <summary>Open the port for a programming tool.</summary>
        public void Listen(int port)
        {
            if(listener != null)
            {
                throw new RecoverableException($"Already listening on port {Port}");
            }
            try
            {
                listener = new TcpListener(IPAddress.Loopback, port);
                listener.Start(1);
            }
            catch(SocketException e)
            {
                listener = null;
                throw new RecoverableException($"Port {port}: {e.Message}");
            }
            new Thread(Serve) { IsBackground = true, Name = "JTAG chain" }.Start();
        }

        public override void Dispose()
        {
            base.Dispose();
            var socket = listener;
            listener = null;
            socket?.Stop();
        }

        /// <summary>One clock of TCK. The answer is TDO as a tool samples it, before the rising edge.</summary>
        public bool Clock(bool tms, bool tdi)
        {
            var taps = current;
            var tdo = true;
            Clocks++;
            bool? direct = null;
            foreach(var tap in taps)
            {
                if(tap is IJtagPins user && user.TakesPins)
                {
                    direct = user.PinOut;
                    user.Pins(tms, tdi);
                }
            }
            switch(state)
            {
            case State.CaptureDr:
                foreach(var tap in taps)
                {
                    tap.CaptureDr();
                }
                break;
            case State.ShiftDr:
                tdo = taps.Length == 0 || taps[taps.Length - 1].DrOut;
                for(var i = taps.Length - 1; i >= 0; i--)
                {
                    taps[i].ShiftDr(i > 0 ? taps[i - 1].DrOut : tdi);
                }
                break;
            case State.CaptureIr:
                foreach(var tap in taps)
                {
                    tap.CaptureIr();
                }
                break;
            case State.ShiftIr:
                tdo = taps.Length == 0 || taps[taps.Length - 1].IrOut;
                for(var i = taps.Length - 1; i >= 0; i--)
                {
                    taps[i].ShiftIr(i > 0 ? taps[i - 1].IrOut : tdi);
                }
                break;
            case State.Idle:
                foreach(var tap in taps)
                {
                    tap.Idle();
                }
                break;
            }
            var before = state;
            state = next[(int)state, tms ? 1 : 0];
            if(state == before)
            {
                return direct ?? tdo;
            }
            switch(state)
            {
            case State.Reset:
                current = Taps;                             // a device may have opened or closed a port of its own
                foreach(var tap in current)
                {
                    tap.Reset();
                }
                break;
            case State.UpdateDr:
                foreach(var tap in taps)
                {
                    tap.UpdateDr();
                }
                break;
            case State.UpdateIr:
                foreach(var tap in taps)
                {
                    tap.UpdateIr();
                }
                break;
            }
            return direct ?? tdo;
        }

        private JtagTap[] Taps => ChildCollection.OrderBy(c => c.Key).SelectMany(c => c.Value.Taps).ToArray();

        // ---- the network side ----

        private void Serve()
        {
            while(true)
            {
                var socket = listener;
                if(socket == null)
                {
                    return;
                }
                try
                {
                    using(var client = socket.AcceptTcpClient())
                    {
                        client.NoDelay = true;
                        this.Log(LogLevel.Info, "A programming tool connected");
                        Talk(new Wire(client.GetStream()));
                        this.Log(LogLevel.Info, "The programming tool left");
                    }
                }
                catch(Exception e) when(e is SocketException || e is ObjectDisposedException || e is System.IO.IOException || e is InvalidOperationException)
                {
                    this.Log(LogLevel.Debug, "Connection ended: {0}", e.Message);
                }
            }
        }

        private void Talk(Wire wire)
        {
            lock(sync)
            {
                current = Taps;
                if(state == State.Reset)
                {
                    Array.ForEach(current, tap => tap.Reset());
                }
            }
            for(var first = wire.Get(); first >= 0; first = wire.Get())
            {
                switch((char)first)
                {
                case 'g':                                   // getinfo:
                    wire.Skip("etinfo:".Length);
                    wire.Put(Encoding.ASCII.GetBytes($"xvcServer_v1.0:{VectorBytes / 2}\n"));
                    break;
                case 's':                                   // settck: or shift:
                    if(wire.Get() == 'e')
                    {
                        wire.Skip("ttck:".Length);
                        wire.Put(wire.Get(4));
                    }
                    else
                    {
                        wire.Skip("ift:".Length);
                        Shift(wire);
                    }
                    break;
                case 'R':                                   // remote bitbang: sample, drive, LED, reset, quit
                    lock(sync)
                    {
                        wire.Put(new[] { (byte)(pinTdo ? '1' : '0') });
                    }
                    break;
                case 'B': case 'b': case 'r': case 't': case 'u': case '\n': case ' ':
                    break;
                case 'Q':
                    return;
                default:
                    if(first >= '0' && first <= '7')
                    {
                        Pins(first - '0');
                    }
                    break;
                }
                if(!wire.More)
                {
                    wire.Flush();
                }
            }
        }

        private void Shift(Wire wire)
        {
            var bits = BitConverter.ToInt32(wire.Get(4), 0);
            var bytes = (bits + 7) / 8;
            if(bits < 0 || bytes > VectorBytes)
            {
                throw new System.IO.IOException($"a vector of {bits} bits");
            }
            var tms = wire.Get(bytes);
            var tdi = wire.Get(bytes);
            var tdo = new byte[bytes];
            lock(sync)
            {
                for(var i = 0; i < bits; i++)
                {
                    if(Clock((tms[i >> 3] >> (i & 7) & 1) != 0, (tdi[i >> 3] >> (i & 7) & 1) != 0))
                    {
                        tdo[i >> 3] |= (byte)(1 << (i & 7));
                    }
                }
            }
            wire.Put(tdo);
        }

        private void Pins(int value)                        // bit 2 TCK, bit 1 TMS, bit 0 TDI
        {
            lock(sync)
            {
                var clock = (value & 4) != 0;
                if(clock && !pinClock)
                {
                    pinTdo = Clock((value & 2) != 0, (value & 1) != 0);
                }
                else if(!clock && pinClock)
                {
                    pinTdo = Look();                        // TDO changes with the falling edge
                }
                pinClock = clock;
            }
        }

        /// <summary>The level of TDO now: the bit the next clock in a shift state takes.</summary>
        private bool Look()
        {
            foreach(var tap in current)
            {
                if(tap is IJtagPins user && user.TakesPins)
                {
                    return user.PinOut;
                }
            }
            var last = current.Length == 0 ? null : current[current.Length - 1];
            return last == null || (state == State.ShiftDr ? last.DrOut : state != State.ShiftIr || last.IrOut);
        }

        private readonly object sync = new object();
        private JtagTap[] current = new JtagTap[0];
        private State state;
        private bool pinClock, pinTdo = true;
        private volatile TcpListener listener;

        // Half of it is announced: openFPGALoader 1.1 and 1.2 raise TMS too early in a last packet over 8192 bytes.
        private const int VectorBytes = 32768;

        private static readonly State[,] next =
        {
            { State.Idle, State.Reset },                    // Reset
            { State.Idle, State.SelectDr },                 // Idle
            { State.CaptureDr, State.SelectIr },            // SelectDr
            { State.ShiftDr, State.Exit1Dr },               // CaptureDr
            { State.ShiftDr, State.Exit1Dr },               // ShiftDr
            { State.PauseDr, State.UpdateDr },              // Exit1Dr
            { State.PauseDr, State.Exit2Dr },               // PauseDr
            { State.ShiftDr, State.UpdateDr },              // Exit2Dr
            { State.Idle, State.SelectDr },                 // UpdateDr
            { State.CaptureIr, State.Reset },               // SelectIr
            { State.ShiftIr, State.Exit1Ir },               // CaptureIr
            { State.ShiftIr, State.Exit1Ir },               // ShiftIr
            { State.PauseIr, State.UpdateIr },              // Exit1Ir
            { State.PauseIr, State.Exit2Ir },               // PauseIr
            { State.ShiftIr, State.UpdateIr },              // Exit2Ir
            { State.Idle, State.SelectDr },                 // UpdateIr
        };

        private enum State
        {
            Reset, Idle, SelectDr, CaptureDr, ShiftDr, Exit1Dr, PauseDr, Exit2Dr, UpdateDr,
            SelectIr, CaptureIr, ShiftIr, Exit1Ir, PauseIr, Exit2Ir, UpdateIr,
        }

        /// <summary>Buffered reading and writing of one connection.</summary>
        private class Wire
        {
            public Wire(NetworkStream stream)
            {
                this.stream = stream;
            }

            public bool More => at < filled || stream.DataAvailable;

            public int Get()
            {
                if(at == filled)
                {
                    Flush();
                    at = 0;
                    filled = stream.Read(buffer, 0, buffer.Length);
                    if(filled <= 0)
                    {
                        filled = 0;
                        return -1;
                    }
                }
                return buffer[at++];
            }

            public byte[] Get(int count)
            {
                var bytes = new byte[count];
                for(var i = 0; i < count; i++)
                {
                    var value = Get();
                    if(value < 0)
                    {
                        throw new System.IO.IOException("closed in the middle of a message");
                    }
                    bytes[i] = (byte)value;
                }
                return bytes;
            }

            public void Skip(int count) => Get(count);

            public void Put(byte[] bytes) => output.Write(bytes, 0, bytes.Length);

            public void Flush()
            {
                if(output.Length > 0)
                {
                    stream.Write(output.GetBuffer(), 0, (int)output.Length);
                    output.SetLength(0);
                }
            }

            private readonly NetworkStream stream;
            private readonly byte[] buffer = new byte[65536];
            private readonly System.IO.MemoryStream output = new System.IO.MemoryStream();
            private int at, filled;
        }
    }
}
