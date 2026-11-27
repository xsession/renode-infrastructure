//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Wireless
{
    /// <summary>
    /// Semtech SX1276/77/78/79 LoRa transceiver (LoRa modem; the FSK/OOK modem keeps its registers only).
    /// SPI: the first byte of a transaction is the register address (bit 7 set for writes), the following bytes
    /// auto-increment the address except for RegFifo (0x00), which moves through the 256-byte FIFO with
    /// RegFifoAddrPtr. Transactions end on the rising edge of NSS (GPIO input 0); NRESET (input 1) low resets;
    /// input 2 is the supply (when connected: low = unpowered, SPI reads 0).
    /// TX sends RegPayloadLength bytes from RegFifoTxBaseAddr after the LoRa time on air for the configured SF, BW,
    /// CR, preamble and header, then raises TxDone and returns to standby. RX (continuous or single) accepts frames
    /// from the wireless medium (or <see cref="InjectPacket"/>) sent with the same frequency, SF and BW (and sync
    /// word / IQ), stores them at RegFifoRxBaseAddr and raises RxDone (PayloadCrcError for <see cref="InjectCrcError"/>);
    /// RX single times out after RegSymbTimeout symbols. CAD reports CadDone (and CadDetected while another radio
    /// on the channel transmits). DIO0..DIO5 (GPIO outputs 0..5) follow RegDioMapping1/2 for the LoRa signals.
    /// Frames on the medium carry a header [SF, BW, CR, sync word, invertIQ, CRC on, RSSI] before the payload.
    /// </summary>
    public class SX127x : IRadio, ISPIPeripheral, INumberedGPIOOutput, IGPIOReceiver
    {
        public SX127x(IMachine machine, int version = 0x12, long crystal = 32000000)
        {
            this.machine = machine;
            this.version = version;
            this.crystal = crystal;
            var c = new Dictionary<int, IGPIO>();
            for(var i = 0; i < 6; i++)
            {
                c[i] = new GPIO();
            }
            Connections = c;
            air = new LimitTimer(machine.ClockSource, 1000000, this, "air", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            air.LimitReached += OnAirTimerExpired;
            Reset();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public event Action<IRadio, byte[]> FrameSent;

        /// <summary>RSSI (dBm) reported for received packets and RssiValue.</summary>
        public int Rssi { get; set; } = -60;

        /// <summary>SNR (dB) reported for received packets.</summary>
        public double Snr { get; set; } = 9.5;

        /// <summary>The next received packet is reported with a payload CRC error.</summary>
        public bool InjectCrcError { get; set; }

        public int PacketsSent { get; private set; }
        public int PacketsReceived { get; private set; }
        public string LastSentPacket { get; private set; } = "";
        public string LastReceivedPacket { get; private set; } = "";

        /// <summary>Carrier frequency in Hz (RegFrf * F_XOSC / 2^19).</summary>
        public long Frequency => (long)(((ulong)regs[0x06] << 16 | (ulong)regs[0x07] << 8 | regs[0x08]) * (ulong)crystal >> 19);

        public int SpreadingFactor => Math.Max(6, regs[0x1E] >> 4);

        public int BandwidthHz => Bandwidths[Math.Min(9, regs[0x1D] >> 4)];

        public string Mode => ModeNames[regs[0x01] & 7];

        public int Channel
        {
            get => (int)(Frequency / 1000);
            set { }
        }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            foreach(var kv in ResetValues)
            {
                regs[kv.Key] = kv.Value;
            }
            regs[0x42] = (byte)version;
            Array.Clear(fifo, 0, fifo.Length);
            air.Enabled = false;
            state = State.Idle;
            address = -1;
            write = false;
            nss = true;
            foreach(var g in Connections.Values)
            {
                g.Unset();
            }
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0)
            {
                if(value && !nss)
                {
                    FinishTransmission();
                }
                nss = value;
            }
            else if(number == 1)
            {
                if(!value)
                {
                    Reset();
                }
            }
            else if(number == 2)
            {
                // supply (e.g. a PMIC rail): off resets the chip and leaves it deaf until power returns
                if(value != powered)
                {
                    powered = value;
                    Reset();
                    this.Log(LogLevel.Info, "Power {0}", value ? "on" : "off");
                }
            }
        }

        /// <summary>Supply state (GPIO input 2 when connected; on otherwise).</summary>
        public bool Powered => powered;

        public byte Transmit(byte data)
        {
            if(!powered)
            {
                return 0;
            }
            if(address < 0)
            {
                write = (data & 0x80) != 0;
                address = data & 0x7F;
                return 0;
            }
            byte r;
            if(address == 0x00)
            {
                var p = regs[0x0D];
                r = fifo[p];
                if(write)
                {
                    fifo[p] = data;
                }
                regs[0x0D] = (byte)(p + 1);
                return r;
            }
            r = ReadRegister(address);
            if(write)
            {
                WriteRegister(address, data);
            }
            address = (address + 1) & 0x7F;
            return r;
        }

        public void FinishTransmission()
        {
            address = -1;
            write = false;
        }

        public void ReceiveFrame(byte[] frame, IRadio sender)
        {
            if(frame.Length < HeaderLength)
            {
                return;
            }
            var sf = frame[0];
            var bw = frame[1];
            var sync = frame[3];
            var iq = frame[4] != 0;
            if(!IsLoRa || (state != State.RxContinuous && state != State.RxSingle))
            {
                return;
            }
            if(sf != SpreadingFactor || bw != (regs[0x1D] >> 4) || sync != regs[0x39] || iq != InvertedIq)
            {
                this.Log(LogLevel.Debug, "Ignoring frame with SF{0}, BW index {1}, sync 0x{2:X2}", sf, bw, sync);
                return;
            }
            var rssi = (sbyte)frame[6];
            // RegHopChannel.CrcOnPayload reports whether the received header announced a payload CRC
            regs[0x1C] = (byte)((regs[0x1C] & ~0x40) | (frame[5] != 0 ? 0x40 : 0));
            Deliver(frame.Skip(HeaderLength).ToArray(), rssi, false);
        }

        /// <summary>Delivers a packet (hex string) as if received now (the radio must be in RX).</summary>
        public void InjectPacket(string hex)
        {
            var bytes = Enumerable.Range(0, hex.Length / 2).Select(i => Convert.ToByte(hex.Substring(2 * i, 2), 16)).ToArray();
            if(state != State.RxContinuous && state != State.RxSingle)
            {
                this.Log(LogLevel.Warning, "Packet injected while not receiving (mode {0})", Mode);
                return;
            }
            regs[0x1C] = (byte)((regs[0x1C] & ~0x40) | (regs[0x1E] & 0x04) << 4);
            Deliver(bytes, Rssi, InjectCrcError);
            InjectCrcError = false;
        }

        private bool IsLoRa => (regs[0x01] & 0x80) != 0;

        private bool InvertedIq => (regs[0x33] & 0x40) != 0;

        private byte ReadRegister(int a)
        {
            switch(a)
            {
            case 0x1B: return (byte)Math.Max(0, Math.Min(255, Rssi + (LowFrequency ? 164 : 157) - 5));
            case 0x2C: return (byte)Random.Next(256);   // RegRssiWideband: random bits for seeding
            case 0x18: return (byte)(state == State.RxContinuous || state == State.RxSingle ? 0x04 : 0x10);
            default: return regs[a];
            }
        }

        private bool LowFrequency => Frequency < 779000000;

        private void WriteRegister(int a, byte v)
        {
            switch(a)
            {
            case 0x01:
                // LongRangeMode may only change in sleep
                if(((regs[0x01] ^ v) & 0x80) != 0 && (regs[0x01] & 7) != 0)
                {
                    v = (byte)((v & 0x7F) | (regs[0x01] & 0x80));
                }
                regs[0x01] = v;
                ChangeMode(v & 7);
                return;
            case 0x12:
                regs[0x12] &= (byte)~v;
                UpdateDio();
                return;
            case 0x42:
            case 0x13:
            case 0x10:
            case 0x14: case 0x15: case 0x16: case 0x17: case 0x19: case 0x1A:
                return;   // read-only
            case 0x40:
            case 0x41:
                regs[a] = v;
                UpdateDio();
                return;
            }
            regs[a] = v;
        }

        private void ChangeMode(int mode)
        {
            air.Enabled = false;
            switch(mode)
            {
            case 0:
            case 1:
            case 2:
            case 4:
                state = State.Idle;
                break;
            case 3:
                StartTx();
                break;
            case 5:
                state = State.RxContinuous;
                break;
            case 6:
                state = State.RxSingle;
                var symbols = ((regs[0x1E] & 3) << 8) | regs[0x1F];
                StartAirTimer(Math.Max(4, symbols) * SymbolSeconds);
                break;
            case 7:
                state = State.Cad;
                StartAirTimer(2 * SymbolSeconds);
                break;
            }
        }

        private void StartTx()
        {
            if(!IsLoRa)
            {
                this.Log(LogLevel.Warning, "FSK/OOK transmission is not modelled");
                state = State.Idle;
                return;
            }
            var len = regs[0x22];
            var payload = new byte[len];
            for(var i = 0; i < len; i++)
            {
                payload[i] = fifo[(regs[0x0E] + i) & 0xFF];
            }
            txPayload = payload;
            state = State.Tx;
            StartAirTimer(TimeOnAir(len));
        }

        private void OnAirTimerExpired()
        {
            switch(state)
            {
            case State.Tx:
                PacketsSent++;
                LastSentPacket = string.Concat(txPayload.Select(b => b.ToString("X2")));
                this.Log(LogLevel.Info, "TX {0} bytes at {1} Hz SF{2}: {3}", txPayload.Length, Frequency, SpreadingFactor, LastSentPacket);
                var frame = new byte[] { (byte)SpreadingFactor, (byte)(regs[0x1D] >> 4), (byte)((regs[0x1D] >> 1) & 7),
                    regs[0x39], (byte)(InvertedIq ? 1 : 0), (byte)((regs[0x1E] >> 2) & 1), (byte)(sbyte)Rssi }
                    .Concat(txPayload).ToArray();
                FrameSent?.Invoke(this, frame);
                regs[0x12] |= TxDone;
                EnterStandby();
                break;
            case State.RxSingle:
                regs[0x12] |= RxTimeout;
                EnterStandby();
                break;
            case State.Cad:
                regs[0x12] |= CadDone;
                EnterStandby();
                break;
            }
            UpdateDio();
        }

        private void EnterStandby()
        {
            state = State.Idle;
            regs[0x01] = (byte)((regs[0x01] & 0xF8) | 1);
        }

        private void Deliver(byte[] payload, int rssi, bool crcError)
        {
            var start = regs[0x0F];
            for(var i = 0; i < payload.Length; i++)
            {
                fifo[(start + i) & 0xFF] = payload[i];
            }
            regs[0x10] = start;
            regs[0x13] = (byte)payload.Length;
            regs[0x19] = (byte)(sbyte)Math.Round(Snr * 4);
            regs[0x1A] = (byte)Math.Max(0, Math.Min(255, rssi + (LowFrequency ? 164 : 157)));
            regs[0x12] |= (byte)(RxDone | ValidHeader | (crcError ? PayloadCrcError : 0));
            PacketsReceived++;
            LastReceivedPacket = string.Concat(payload.Select(b => b.ToString("X2")));
            this.Log(LogLevel.Info, "RX {0} bytes: {1}", payload.Length, LastReceivedPacket);
            if(state == State.RxSingle)
            {
                air.Enabled = false;
                EnterStandby();
            }
            UpdateDio();
        }

        private void UpdateDio()
        {
            var flags = regs[0x12] & ~regs[0x11];
            var m1 = regs[0x40];
            var m2 = regs[0x41];
            // LoRa mapping table: DIO0 RxDone/TxDone/CadDone, DIO1 RxTimeout/FhssChange/CadDetected,
            // DIO2 FhssChange, DIO3 CadDone/ValidHeader/PayloadCrcError
            bool[] dio =
            {
                Pick(m1 >> 6, flags & RxDone, flags & TxDone, flags & CadDone, 0),
                Pick((m1 >> 4) & 3, flags & RxTimeout, flags & 2, flags & CadDetected, 0),
                Pick((m1 >> 2) & 3, flags & 2, flags & 2, flags & 2, 0),
                Pick(m1 & 3, flags & CadDone, flags & ValidHeader, flags & PayloadCrcError, 0),
                Pick(m2 >> 6, flags & CadDetected, 0, 0, 0),
                Pick((m2 >> 4) & 3, 0, 0, 0, 0),
            };
            for(var i = 0; i < 6; i++)
            {
                Connections[i].Set(dio[i]);
            }
        }

        private static bool Pick(int mapping, int a, int b, int c, int d) =>
            (mapping == 0 ? a : mapping == 1 ? b : mapping == 2 ? c : d) != 0;

        private void StartAirTimer(double seconds)
        {
            air.Enabled = false;
            air.Value = 0;
            air.Limit = Math.Max(1UL, (ulong)(seconds * 1e6));
            air.Enabled = true;
        }

        private double SymbolSeconds => Math.Pow(2, SpreadingFactor) / BandwidthHz;

        /// <summary>LoRa time on air (Semtech AN1200.13) for a payload of <paramref name="length"/> bytes.</summary>
        public double TimeOnAir(int length)
        {
            var sf = SpreadingFactor;
            var cr = Math.Max(1, (regs[0x1D] >> 1) & 7);
            var implicitHeader = (regs[0x1D] & 1) != 0;
            var crc = (regs[0x1E] & 4) != 0;
            var ldro = (regs[0x26] & 8) != 0;
            var preamble = (regs[0x20] << 8) | regs[0x21];
            var tSym = SymbolSeconds;
            var num = 8.0 * length - 4 * sf + 28 + (crc ? 16 : 0) - (implicitHeader ? 20 : 0);
            var payloadSymbols = 8 + Math.Max(Math.Ceiling(num / (4.0 * (sf - (ldro ? 2 : 0)))) * (cr + 4), 0);
            return (preamble + 4.25) * tSym + payloadSymbols * tSym;
        }

        private bool powered = true;
        private State state;
        private int address;
        private bool write;
        private bool nss;
        private byte[] txPayload = new byte[0];
        private readonly int version;
        private readonly long crystal;
        private readonly byte[] regs = new byte[0x80];
        private readonly byte[] fifo = new byte[256];
        private readonly LimitTimer air;
        private readonly IMachine machine;
        // seeded from the machine name, so radios on different boards produce different "noise"
        private Random Random => random ?? (random = new Random(1 ^ ESP8266.ESP8266_Registers.StableHash(
            Antmicro.Renode.Core.EmulationManager.Instance.CurrentEmulation.TryGetMachineName(machine, out var n) ? n : "")));
        private Random random;

        private const int HeaderLength = 7;
        private const byte RxTimeout = 0x80, RxDone = 0x40, PayloadCrcError = 0x20, ValidHeader = 0x10, TxDone = 0x08,
            CadDone = 0x04, CadDetected = 0x01;
        private static readonly int[] Bandwidths = { 7800, 10400, 15600, 20800, 31250, 41700, 62500, 125000, 250000, 500000 };
        private static readonly string[] ModeNames = { "SLEEP", "STDBY", "FSTX", "TX", "FSRX", "RXCONTINUOUS", "RXSINGLE", "CAD" };
        private static readonly Dictionary<int, byte> ResetValues = new Dictionary<int, byte>
        {
            { 0x01, 0x09 }, { 0x02, 0x1A }, { 0x03, 0x0B }, { 0x05, 0x52 }, { 0x06, 0x6C }, { 0x07, 0x80 },
            { 0x09, 0x4F }, { 0x0A, 0x09 }, { 0x0B, 0x2B }, { 0x0C, 0x20 }, { 0x0E, 0x80 }, { 0x0F, 0x00 },
            { 0x1D, 0x72 }, { 0x1E, 0x70 }, { 0x1F, 0x64 }, { 0x20, 0x00 }, { 0x21, 0x08 }, { 0x22, 0x01 },
            { 0x23, 0xFF }, { 0x26, 0x04 }, { 0x31, 0xC3 }, { 0x33, 0x27 }, { 0x37, 0x0A }, { 0x39, 0x12 },
            { 0x4B, 0x09 }, { 0x4D, 0x84 },
        };

        private enum State
        {
            Idle,
            Tx,
            RxContinuous,
            RxSingle,
            Cad,
        }
    }
}
