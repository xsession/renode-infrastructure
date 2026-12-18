//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Amphenol Telaire T6713 CO2 module (T6713: 0-2000 ppm, T6713-5K: 0-5000 ppm; <c>range</c>), from the T67XX user
    /// instructions Rev 3: I2C slave at 0x15 (register it on the I2C bus) and a UART (pass <c>uart</c>; Modbus RTU, slave
    /// 0x15, 19200 bps, 8 data bits, even parity: an exshinetech copy of the data sheet; 1 stop bit assumed).
    /// Both carry the same Modbus PDUs (on I2C without address and CRC): 04 input registers 0x1389 firmware
    /// (<see cref="Firmware"/>), 0x138A status, 0x138B gas ppm; 05 coils 0x03E8 reset (FF00, no answer), 0x03EC
    /// single-point calibration (FF00 start, 0000 stop; about 6 min: <see cref="CalibrationTime"/>), 0x03EE ABC
    /// (FF00 on, 0000 off; read with 01); 06 / 03 holding 0x0FA5 slave address (new address after a reset).
    /// Answers: 04 -> 04 2n data; 05 and 06 -> an echo; 01 -> 01 01 bit. On I2C the host waits 5-10 ms after the
    /// write; a read sooner returns zeros (<see cref="ResponseDelay"/> 5 ms). Status bits: 0x0001 error, 0x0002 flash
    /// error, 0x0004 calibration error, 0x0800 warm-up, 0x8000 single-point calibration running.
    /// Not given by the sources and chosen here: the firmware revision value (0x0100), the ABC state at delivery (on),
    /// how long the warm-up bit stays (<see cref="WarmUpTime"/> 0 s: the manual gives 120 s to accuracy, not the bit),
    /// the concentration a single-point calibration sets (<see cref="CalibrationPpm"/> 400), readings are not clamped
    /// to the range, other functions / registers get exception 01 / 02, the UART answer delay (<see cref="ReplyLatency"/>).
    /// </summary>
    public class T6713 : II2CPeripheral, IUART
    {
        public T6713(IMachine machine, IUART uart = null, int range = 2000)
        {
            this.machine = machine;
            this.uart = uart;
            Range = range;
            if(uart != null)
            {
                uart.CharReceived += WriteChar;
            }
            Reset();
        }

        public uint BaudRate => 19200;
        public Bits StopBits => Bits.One;
        public Parity ParityBit => Parity.Even;

        [field: Transient]
        public event Action<byte> CharReceived;

        public int Range { get; }
        /// <summary>True CO2 concentration around the sensor (ppm).</summary>
        public int Co2 { get; set; } = 600;
        public int Firmware { get; set; } = 0x0100;
        public double WarmUpTime { get; set; }
        public double CalibrationTime { get; set; } = 360;
        public int CalibrationPpm { get; set; } = 400;
        public double ResponseDelay { get; set; } = 0.005;
        public double ReplyLatency { get; set; } = 0.02;

        public int SlaveAddress { get; private set; } = 0x15;
        public bool Abc { get; private set; }
        public bool Calibrating => calibrationEnd > PartTime.Now(machine);
        public int Offset { get; private set; }
        public int Requests { get; private set; }
        public int Resets { get; private set; }

        public int Reading => Math.Max(0, Co2 + Offset);

        public int Status => (PartTime.Now(machine) < poweredAt + WarmUpTime ? 0x0800 : 0) | (Calibrating ? 0x8000 : 0);

        public void Reset()
        {
            SlaveAddress = pendingAddress ?? 0x15;
            pendingAddress = null;
            Abc = true;
            calibrationEnd = -1;
            i2cIn.Clear();
            i2cOut = new byte[0];
            rx.Clear();
            poweredAt = PartTime.Now(machine);
            generation++;
        }

        // ---- I2C ----

        public void Write(byte[] data)
        {
            i2cIn.AddRange(data);
            if(i2cIn.Count >= 5)
            {
                var pdu = i2cIn.Take(5).ToArray();
                i2cIn.Clear();
                i2cOut = Handle(pdu) ?? new byte[0];
                i2cPos = 0;
                answeredAt = PartTime.Now(machine);
            }
        }

        public byte[] Read(int count = 1)
        {
            // the bytes of one answer follow each other over the reads of a transfer (the bus may read them one at a time)
            var r = new byte[count];
            var ready = PartTime.Now(machine) - answeredAt >= ResponseDelay;
            for(var i = 0; i < count; i++, i2cPos++)
            {
                r[i] = ready && i2cPos < i2cOut.Length ? i2cOut[i2cPos] : (byte)0;
            }
            return r;
        }

        public void FinishTransmission()
        {
            i2cIn.Clear();
        }

        // ---- UART (Modbus RTU) ----

        public void WriteChar(byte value)
        {
            var now = PartTime.Now(machine);
            if(rx.Count > 0 && now - lastByte > 3.5 * 11 / BaudRate)
            {
                rx.Clear();
            }
            lastByte = now;
            rx.Add(value);
            if(rx.Count < 8)
            {
                return;
            }
            var f = rx.ToArray();
            rx.Clear();
            if(Crc(f, 6) != (f[6] | f[7] << 8) || f[0] != SlaveAddress)
            {
                return;
            }
            var answer = Handle(f.Skip(1).Take(5).ToArray());
            if(answer == null)
            {
                return;
            }
            var r = new List<byte> { (byte)SlaveAddress };
            r.AddRange(answer);
            var crc = Crc(r.ToArray(), r.Count);
            r.Add((byte)crc);
            r.Add((byte)(crc >> 8));
            var bytes = r.ToArray();
            var g = generation;
            PartTime.After(machine, ReplyLatency, () =>
            {
                if(g != generation || (uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05))
                {
                    return;
                }
                foreach(var b in bytes)
                {
                    CharReceived?.Invoke(b);
                    uart?.WriteChar(b);
                }
            });
        }

        // ---- the Modbus PDU ----

        private byte[] Handle(byte[] p)
        {
            Requests++;
            var fc = p[0];
            var reg = p[1] << 8 | p[2];
            var val = p[3] << 8 | p[4];
            switch(fc)
            {
            case 0x04:
            {
                if(val < 1 || val > 3)
                {
                    return new byte[] { (byte)(fc | 0x80), 3 };
                }
                var r = new List<byte> { fc, (byte)(2 * val) };
                for(var i = 0; i < val; i++)
                {
                    int v;
                    switch(reg + i)
                    {
                    case 0x1389: v = Firmware; break;
                    case 0x138A: v = Status; break;
                    case 0x138B: v = Math.Min(0xFFFF, Reading); break;
                    default: return new byte[] { (byte)(fc | 0x80), 2 };
                    }
                    r.Add((byte)(v >> 8));
                    r.Add((byte)v);
                }
                return r.ToArray();
            }
            case 0x01:
                if(reg != 0x03EE)
                {
                    return new byte[] { (byte)(fc | 0x80), 2 };
                }
                return new byte[] { fc, 1, (byte)(Abc ? 1 : 0) };
            case 0x03:
                if(reg != 0x0FA5)
                {
                    return new byte[] { (byte)(fc | 0x80), 2 };
                }
                return new byte[] { fc, 2, 0, (byte)SlaveAddress };
            case 0x05:
            {
                var on = val == 0xFF00;
                if(!on && val != 0)
                {
                    return new byte[] { (byte)(fc | 0x80), 3 };
                }
                switch(reg)
                {
                case 0x03E8:
                    if(on)
                    {
                        Resets++;
                        this.Log(LogLevel.Info, "T6713: reset");
                        Reset();
                    }
                    return null;
                case 0x03EC:
                    if(on)
                    {
                        calibrationEnd = PartTime.Now(machine) + CalibrationTime;
                        var g = generation;
                        PartTime.After(machine, CalibrationTime, () =>
                        {
                            if(g == generation && calibrationEnd > 0)
                            {
                                Offset = CalibrationPpm - Co2;
                                calibrationEnd = -1;
                            }
                        });
                    }
                    else
                    {
                        calibrationEnd = -1;
                    }
                    break;
                case 0x03EE:
                    Abc = on;
                    break;
                default:
                    return new byte[] { (byte)(fc | 0x80), 2 };
                }
                return (byte[])p.Clone();
            }
            case 0x06:
                if(reg != 0x0FA5 || val < 1 || val > 247)
                {
                    return new byte[] { (byte)(fc | 0x80), 2 };
                }
                pendingAddress = val;
                return (byte[])p.Clone();
            default:
                return new byte[] { (byte)(fc | 0x80), 1 };
            }
        }

        private static int Crc(byte[] f, int n)
        {
            var crc = 0xFFFF;
            for(var i = 0; i < n; i++)
            {
                crc ^= f[i];
                for(var k = 0; k < 8; k++)
                {
                    crc = (crc & 1) != 0 ? (crc >> 1) ^ 0xA001 : crc >> 1;
                }
            }
            return crc;
        }

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly List<byte> i2cIn = new List<byte>();
        private readonly List<byte> rx = new List<byte>();
        private byte[] i2cOut = new byte[0];
        private double answeredAt = -1, lastByte, poweredAt, calibrationEnd = -1;
        private int? pendingAddress;
        private int i2cPos;
        private int generation;
    }
}
