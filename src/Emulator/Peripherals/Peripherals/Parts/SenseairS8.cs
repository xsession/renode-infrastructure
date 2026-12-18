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
    /// Senseair S8 NDIR CO2 sensor, a Modbus RTU slave on its UART (9600 bps, 8 data bits, no parity; it receives with
    /// 1 stop bit and sends 2), from "Modbus on Senseair S8" (TDE2067): it answers its own address and 0xFE ("any
    /// sensor"), not 248-253; functions 03 (holding), 04 (input) and 06 (write single, answered with an echo); other
    /// functions get exception 01. Registers (wire address = register number - 1): IR1 MeterStatus
    /// (<see cref="MeterStatus"/>: 01 fatal, 02 offset regulation, 04 algorithm, 08 output, 10 self-diagnostics,
    /// 20 out of range, 40 memory), IR2 AlarmStatus (0), IR3 OutputStatus (bit 1 = PWM at full output), IR4 space CO2
    /// (ppm), IR22 PWM output (0x3FFF = 100 %), IR26/27 sensor type ID (24 bits), IR28 memory map version, IR29 firmware
    /// (high byte main, low byte sub), IR30/31 sensor ID (32 bits); HR1 acknowledgement (0x20 background calibration
    /// done, 0x40 zero calibration done), HR2 special command (write: 0x7C06 background calibration = the reading
    /// becomes 400 ppm, 0x7C07 zero calibration = the reading becomes 0), HR32 ABC period in hours (0 = ABC off).
    /// Exceptions: reserved register 02, address > 0x1F or address + quantity > 0x20 02, quantity 0 or > 8 03; a
    /// malformed frame or wrong CRC is not answered; frames longer than 39 bytes are dropped.
    /// Not given by the sources and chosen here: the default individual address (<c>address</c> = 1), the type ID,
    /// firmware, memory map and sensor ID values (<see cref="SensorTypeId"/> 0x010E00, <see cref="FirmwareVersion"/>
    /// 0x0100, <see cref="MemoryMapVersion"/> 1, <see cref="SensorId"/> 0x00010203: emulator values), the ABC period after delivery (180 h, the value the manual's example reads back), the PWM
    /// full scale (<see cref="PwmFullScale"/> 2000 ppm), the calibration time (<see cref="CalibrationTime"/>, the manual
    /// says to wait at least 2 s), the reply delay (<see cref="ReplyLatency"/>), HR2 reads (exception 02).
    /// </summary>
    public class SenseairS8 : IUART
    {
        public SenseairS8(IMachine machine, IUART uart = null, int address = 1)
        {
            this.machine = machine;
            this.uart = uart;
            Address = address;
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

        public int Address { get; set; }

        /// <summary>True CO2 concentration around the sensor (ppm).</summary>
        public int Co2 { get; set; } = 600;
        public int MeterStatus { get; set; }
        public int SensorTypeId { get; set; } = 0x010E00;
        public int MemoryMapVersion { get; set; } = 1;
        public int FirmwareVersion { get; set; } = 0x0100;
        public uint SensorId { get; set; } = 0x00010203;
        public int PwmFullScale { get; set; } = 2000;
        public double CalibrationTime { get; set; } = 2.0;
        public double ReplyLatency { get; set; } = 0.02;

        public int AbcPeriod { get; private set; }
        public int Acknowledgement { get; private set; }
        public int Offset { get; private set; }
        public int Requests { get; private set; }
        public int Exceptions { get; private set; }

        /// <summary>The CO2 the sensor reports (ppm).</summary>
        public int Reading => Math.Max(0, Co2 + Offset);

        public void Reset()
        {
            rx.Clear();
            AbcPeriod = 180;
            Acknowledgement = 0;
            Offset = 0;
            Requests = 0;
            Exceptions = 0;
            generation++;
        }

        public void WriteChar(byte value)
        {
            var now = PartTime.Now(machine);
            // Modbus RTU: 3.5 character times of silence end a frame
            if(rx.Count > 0 && now - lastByte > 3.5 * 11 / BaudRate)
            {
                rx.Clear();
            }
            lastByte = now;
            rx.Add(value);
            if(rx.Count > 39)
            {
                rx.Clear();
                return;
            }
            if(rx.Count < 8)
            {
                return;
            }
            var f = rx.ToArray();
            if(Crc(f, 6) != (f[6] | f[7] << 8))
            {
                return;   // not complete yet (or garbage: cleared by the next silence)
            }
            rx.Clear();
            Frame(f);
        }

        private void Frame(byte[] f)
        {
            var a = f[0];
            if(a != Address && a != 0xFE)
            {
                return;
            }
            Requests++;
            var fc = f[1];
            var reg = f[2] << 8 | f[3];
            var val = f[4] << 8 | f[5];
            switch(fc)
            {
            case 0x03:
            case 0x04:
            {
                if(val == 0 || val > 8)
                {
                    Exception(a, fc, 3);
                    return;
                }
                if(reg > 0x1F || reg + val > 0x20)
                {
                    Exception(a, fc, 2);
                    return;
                }
                var r = new List<byte> { a, fc, (byte)(2 * val) };
                for(var i = 0; i < val; i++)
                {
                    var v = fc == 0x04 ? Input(reg + i) : Holding(reg + i);
                    if(v == null)
                    {
                        Exception(a, fc, 2);
                        return;
                    }
                    r.Add((byte)(v.Value >> 8));
                    r.Add((byte)v.Value);
                }
                Reply(r);
                return;
            }
            case 0x06:
                if(reg > 0x1F || !WriteHolding(reg, val))
                {
                    Exception(a, fc, 2);
                    return;
                }
                Reply(new List<byte>(f).GetRange(0, 6));
                return;
            default:
                Exception(a, fc, 1);
                return;
            }
        }

        private int? Input(int r)
        {
            var reading = Math.Min(0xFFFF, Reading);
            switch(r)
            {
            case 0: return MeterStatus & 0x7F;
            case 1: return 0;
            case 2: return reading >= PwmFullScale ? 2 : 0;
            case 3: return reading;
            case 21: return (int)Math.Round(Math.Min(1.0, reading / (double)Math.Max(1, PwmFullScale)) * 0x3FFF);
            case 25: return (SensorTypeId >> 16) & 0xFF;
            case 26: return SensorTypeId & 0xFFFF;
            case 27: return MemoryMapVersion;
            case 28: return FirmwareVersion;
            case 29: return (int)(SensorId >> 16);
            case 30: return (int)(SensorId & 0xFFFF);
            default: return null;
            }
        }

        private int? Holding(int r)
        {
            switch(r)
            {
            case 0: return Acknowledgement;
            case 31: return AbcPeriod;
            default: return null;
            }
        }

        private bool WriteHolding(int r, int v)
        {
            switch(r)
            {
            case 0:
                Acknowledgement = v;
                return true;
            case 1:
                if(v == 0x7C06 || v == 0x7C07)
                {
                    var g = generation;
                    PartTime.After(machine, CalibrationTime, () =>
                    {
                        if(g != generation)
                        {
                            return;
                        }
                        if(v == 0x7C06)
                        {
                            Offset = 400 - Co2;
                            Acknowledgement |= 0x20;
                        }
                        else
                        {
                            Offset = -Co2;
                            Acknowledgement |= 0x40;
                        }
                        this.Log(LogLevel.Info, "S8: {0} calibration done", v == 0x7C06 ? "background" : "zero");
                    });
                }
                return true;
            case 31:
                AbcPeriod = v;
                return true;
            default:
                return false;
            }
        }

        private void Exception(byte a, byte fc, byte code)
        {
            Exceptions++;
            Reply(new List<byte> { a, (byte)(fc | 0x80), code });
        }

        private void Reply(List<byte> r)
        {
            var crc = Crc(r.ToArray(), r.Count);
            r.Add((byte)crc);
            r.Add((byte)(crc >> 8));
            var bytes = r.ToArray();
            var g = generation;
            PartTime.After(machine, ReplyLatency, () =>
            {
                if(g != generation)
                {
                    return;
                }
                if(uart != null && uart.BaudRate != 0 && Math.Abs((double)uart.BaudRate - BaudRate) > BaudRate * 0.05)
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
        private readonly List<byte> rx = new List<byte>();
        private double lastByte;
        private int generation;
    }
}
