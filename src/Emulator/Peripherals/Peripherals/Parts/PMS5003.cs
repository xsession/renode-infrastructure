//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Plantower PMS5003 laser particulate sensor, a UART device (9600 8N1). Attach it to an MCU UART by passing it
    /// as <c>uart</c>, or to a <see cref="PinUART"/> (SoftwareSerial pins) with AttachDevice.
    /// Output frame (data manual appendix I): 42 4D, frame length 00 1C (2x13+2), thirteen big-endian words -
    /// PM1.0/PM2.5/PM10 CF=1, PM1.0/PM2.5/PM10 atmospheric (ug/m3), the numbers of particles beyond 0.3, 0.5, 1.0,
    /// 2.5, 5.0 and 10 um in 0.1 L, a reserved word - and a 16-bit check code, the sum of all bytes before it.
    /// Active mode (the power-up default) sends a frame every <see cref="ActiveInterval"/> s (the manual's stable mode,
    /// 2.3 s). Host commands (appendix II) are 42 4D CMD DATAH DATAL LRCH LRCL with the same sum: E2 reads one frame
    /// (passive mode), E1 00/01 switches to passive/active, E4 00/01 sleeps/wakes. GPIO input 0 is SET (low: sleep,
    /// high or unconnected: working), input 1 is RESET (low: the module is held in reset; on release it restarts in
    /// active mode). Asleep, the sensor sends nothing and ignores E2.
    /// Not in the data manual, so chosen here: the first active frame comes <see cref="ActiveInterval"/> s after power
    /// up or wake-up, the E2 answer comes <see cref="ReadLatency"/> s after the command, and E1/E4 are not answered
    /// (the manual lists an answer only for E2). Commands with a wrong check code are ignored.
    /// </summary>
    public class PMS5003 : IUART, IGPIOReceiver
    {
        public PMS5003(IMachine machine, IUART uart = null)
        {
            this.machine = machine;
            this.uart = uart;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Reset();
        }

        public uint BaudRate => 9600;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.None;

        [field: Transient]
        public event Action<byte> CharReceived;

        // mass concentrations (ug/m3), atmospheric environment
        public int Pm1 { get; set; } = 8;
        public int Pm25 { get; set; } = 12;
        public int Pm10 { get; set; } = 15;
        // mass concentrations (ug/m3), CF=1 standard particle
        public int Pm1Cf1 { get; set; } = 9;
        public int Pm25Cf1 { get; set; } = 13;
        public int Pm10Cf1 { get; set; } = 17;
        // particles beyond 0.3, 0.5, 1.0, 2.5, 5.0, 10 um in 0.1 L of air
        public int Count03 { get; set; } = 1500;
        public int Count05 { get; set; } = 450;
        public int Count10 { get; set; } = 80;
        public int Count25 { get; set; } = 10;
        public int Count50 { get; set; } = 3;
        public int Count100 { get; set; } = 1;

        public double ActiveInterval { get; set; } = 2.3;
        public double ReadLatency { get; set; } = 0.005;

        public bool Passive { get; private set; }
        public bool Sleeping => sleepCommand || !setPin;
        public bool InReset => !resetPin;
        public int FramesSent { get; private set; }
        public int Commands { get; private set; }
        public string Mode => InReset ? "reset" : Sleeping ? "sleep" : Passive ? "passive" : "active";

        public void Reset()
        {
            rx.Clear();
            Passive = false;
            sleepCommand = false;
            setPin = true;
            resetPin = true;
            FramesSent = 0;
            Commands = 0;
            Restart();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                if(value == setPin)
                {
                    return;
                }
                setPin = value;
                Restart();
            }
            else if(number == 1)
            {
                if(value == resetPin)
                {
                    return;
                }
                resetPin = value;
                if(value)
                {
                    // released from reset: power-up state
                    Passive = false;
                    sleepCommand = false;
                    rx.Clear();
                }
                Restart();
            }
        }

        public void WriteChar(byte value)
        {
            if(InReset)
            {
                return;
            }
            if(rx.Count == 0 && value != 0x42)
            {
                return;
            }
            if(rx.Count == 1 && value != 0x4D)
            {
                rx.Clear();
                if(value == 0x42)
                {
                    rx.Add(value);
                }
                return;
            }
            rx.Add(value);
            if(rx.Count < 7)
            {
                return;
            }
            var f = rx.ToArray();
            rx.Clear();
            var sum = 0;
            for(var i = 0; i < 5; i++)
            {
                sum += f[i];
            }
            if(((f[5] << 8) | f[6]) != (sum & 0xFFFF))
            {
                this.Log(LogLevel.Warning, "PMS5003: bad check code in command {0:X2}", f[2]);
                return;
            }
            Command(f[2], f[4]);
        }

        private void Command(byte cmd, byte data)
        {
            Commands++;
            switch(cmd)
            {
            case 0xE2:
                if(!Sleeping)
                {
                    var g = generation;
                    PartTime.After(machine, ReadLatency, () =>
                    {
                        if(g == generation && !Sleeping)
                        {
                            SendFrame();
                        }
                    });
                }
                break;
            case 0xE1:
                Passive = data == 0x00;
                Restart();
                break;
            case 0xE4:
                sleepCommand = data == 0x00;
                Restart();
                break;
            default:
                this.Log(LogLevel.Warning, "PMS5003: unknown command {0:X2}", cmd);
                break;
            }
        }

        // (re)starts the active-mode output in the current state
        private void Restart()
        {
            var g = ++generation;
            if(InReset || Sleeping || Passive)
            {
                return;
            }
            Action tick = null;
            tick = () =>
            {
                if(g != generation)
                {
                    return;
                }
                SendFrame();
                PartTime.After(machine, ActiveInterval, tick);
            };
            PartTime.After(machine, ActiveInterval, tick);
        }

        private void SendFrame()
        {
            var words = new[] { Pm1Cf1, Pm25Cf1, Pm10Cf1, Pm1, Pm25, Pm10, Count03, Count05, Count10, Count25, Count50, Count100, 0 };
            var f = new byte[32];
            f[0] = 0x42;
            f[1] = 0x4D;
            f[2] = 0x00;
            f[3] = 2 * 13 + 2;
            for(var i = 0; i < 13; i++)
            {
                var w = Math.Max(0, Math.Min(0xFFFF, words[i]));
                f[4 + 2 * i] = (byte)(w >> 8);
                f[5 + 2 * i] = (byte)w;
            }
            var sum = 0;
            for(var i = 0; i < 30; i++)
            {
                sum += f[i];
            }
            f[30] = (byte)(sum >> 8);
            f[31] = (byte)sum;
            FramesSent++;
            Send(f);
        }

        private void Send(byte[] bytes)
        {
            // a receiver at another baud rate sees garbage: nothing is delivered
            if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
            {
                return;
            }
            foreach(var b in bytes)
            {
                CharReceived?.Invoke(b);
                uart?.WriteChar(b);
            }
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> rx = new List<byte>();
        private bool sleepCommand, setPin, resetPin;
        private int generation;
    }
}
