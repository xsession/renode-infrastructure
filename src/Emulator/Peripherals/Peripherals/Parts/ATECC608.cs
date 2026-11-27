//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Microchip ATECC608A / ATECC508A CryptoAuthentication device on I2C at 0x60 (Arduino Nano 33 IoT, MKR WiFi 1010,
    /// Nano RP2040 Connect), as the ArduinoECCX08 library uses it.
    /// <list type="bullet">
    /// <item>Framing: a command [0x03, count, opcode, param1, param2 (LE), data, CRC-16] (polynomial 0x8005, bit-reflected
    /// input as the datasheet's), answered by [count, data, CRC]. A read with no pending answer returns the wake
    /// answer 0x11 (the wake pulse itself is a transfer to address 0, which nothing acknowledges). Word-address
    /// writes 0x01 (sleep) and 0x02 (idle) are accepted.</item>
    /// <item>Commands: Info (revision 0x00006002, or 0x00005000 for the 508A), Random, Read and Write (config, OTP
    /// and data zones, 4 or 32 bytes), Lock (config / data; the lock bytes 86-87), GenKey (a new P-256 private key in a
    /// slot, or its public key), Nonce pass-through (TempKey), Sign external (ECDSA P-256 of TempKey with a slot's
    /// key, r||s), Verify external (signature and public key against TempKey; status 1 on mismatch), SHA-256
    /// start/update/end and HMAC-SHA256 with a slot key.</item>
    /// </list>
    /// The config zone starts with the serial number 01 23 ... EE and both zones unlocked (0x55).
    /// </summary>
    public class ATECC608 : II2CPeripheral
    {
        public ATECC608(IMachine machine, string model = "ATECC608A", string serial = "0123A5B6C7D8E9F0EE")
        {
            revision = model.ToUpperInvariant() == "ATECC508A" ? new byte[] { 0x00, 0x00, 0x50, 0x00 } : new byte[] { 0x00, 0x00, 0x60, 0x02 };
            this.serial = Enumerable.Range(0, serial.Length / 2).Select(i => Convert.ToByte(serial.Substring(2 * i, 2), 16)).ToArray();
            Reset();
        }

        public void Reset()
        {
            Array.Clear(config, 0, config.Length);
            Array.Copy(serial, 0, config, 0, 4);
            Array.Copy(revision, 0, config, 4, 4);
            Array.Copy(serial, 4, config, 8, Math.Min(5, serial.Length - 4));
            config[14] = 0xC0;      // I2C enable
            config[16] = 0xC0;      // I2C address (0x60 << 1)
            config[86] = 0x55;      // LockValue: data/OTP unlocked
            config[87] = 0x55;      // LockConfig: config unlocked
            foreach(var s in slots)
            {
                Array.Clear(s, 0, s.Length);
            }
            Array.Clear(otp, 0, otp.Length);
            response = null;
            tempKey = new byte[32];
            sha = null;
        }

        public bool ConfigLocked => config[87] != 0x55;

        public bool DataLocked => config[86] != 0x55;

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            switch(data[0])
            {
            case 0x00:      // reset the address counter
            case 0x01:      // sleep
            case 0x02:      // idle
                response = null;
                return;
            case 0x03:
                break;
            default:
                return;
            }
            if(data.Length < 8 || data[1] != data.Length - 1)
            {
                Answer(new byte[] { 0x03 });        // parse error
                return;
            }
            var body = data.Skip(1).Take(data.Length - 3).ToArray();
            var crc = data[data.Length - 2] | data[data.Length - 1] << 8;
            if(crc != Crc16(body))
            {
                Answer(new byte[] { 0xFF });        // CRC error
                return;
            }
            var opcode = data[2];
            var p1 = data[3];
            var p2 = data[4] | data[5] << 8;
            var payload = data.Skip(6).Take(data.Length - 8).ToArray();
            try
            {
                Answer(Execute(opcode, p1, p2, payload));
            }
            catch(Exception e)
            {
                this.Log(LogLevel.Warning, "command 0x{0:X2} failed: {1}", opcode, e.Message);
                Answer(new byte[] { 0x0F });        // execution error
            }
        }

        public byte[] Read(int count = 1)
        {
            if(response == null)
            {
                Answer(new byte[] { 0x11 });        // after wake-up
            }
            var r = new byte[count];
            for(var i = 0; i < count; i++)
            {
                r[i] = readPos < response.Length ? response[readPos++] : (byte)0xFF;
            }
            if(readPos >= response.Length)
            {
                response = null;
            }
            return r;
        }

        public void FinishTransmission()
        {
        }

        private byte[] Execute(byte opcode, byte p1, int p2, byte[] data)
        {
            switch(opcode)
            {
            case 0x30:      // Info
                return revision;
            case 0x1B:      // Random
            {
                var r = new byte[32];
                rng.GetBytes(r);
                return r;
            }
            case 0x02:      // Read
                return ReadZone(p1, p2);
            case 0x12:      // Write
                return new[] { WriteZone(p1, p2, data) };
            case 0x17:      // Lock
                if((p1 & 3) == 0)
                {
                    config[87] = 0x00;
                }
                else
                {
                    config[86] = 0x00;
                }
                return new byte[] { 0x00 };
            case 0x40:      // GenKey
                return GenKey(p1, p2);
            case 0x16:      // Nonce
                if((p1 & 3) == 3 && data.Length >= 32)
                {
                    tempKey = data.Take(32).ToArray();
                    return new byte[] { 0x00 };
                }
                // random nonce: TempKey = SHA-256(random || numIn || mode...), answered with the random number
                var rnd = new byte[32];
                rng.GetBytes(rnd);
                using(var h = SHA256.Create())
                {
                    tempKey = h.ComputeHash(rnd.Concat(data).Concat(new byte[] { 0x16, p1, 0x00 }).ToArray());
                }
                return rnd;
            case 0x41:      // Sign (external message in TempKey)
                using(var ec = KeyFromSlot(p2 & 0xF))
                {
                    return ec.SignHash(tempKey);
                }
            case 0x45:      // Verify
            {
                if(data.Length < 128)
                {
                    return new byte[] { 0x03 };
                }
                var parameters = new ECParameters
                {
                    Curve = ECCurve.NamedCurves.nistP256,
                    Q = new ECPoint { X = data.Skip(64).Take(32).ToArray(), Y = data.Skip(96).Take(32).ToArray() },
                };
                using(var ec = ECDsa.Create(parameters))
                {
                    return new byte[] { (byte)(ec.VerifyHash(tempKey, data.Take(64).ToArray()) ? 0x00 : 0x01) };
                }
            }
            case 0x47:      // SHA
                return Sha(p1, p2, data);
            }
            this.Log(LogLevel.Warning, "unsupported command 0x{0:X2}", opcode);
            return new byte[] { 0x03 };
        }

        private byte[] Sha(byte mode, int p2, byte[] data)
        {
            switch(mode & 7)
            {
            case 0:         // start
                sha = new List<byte>();
                hmacKey = null;
                return new byte[] { 0x00 };
            case 4:         // HMAC start with a slot key
                sha = new List<byte>();
                hmacKey = slots[p2 & 0xF].Take(32).ToArray();
                return new byte[] { 0x00 };
            case 1:         // update
                sha?.AddRange(data);
                return new byte[] { 0x00 };
            case 2:         // end
            case 5:         // HMAC end
            {
                sha?.AddRange(data);
                var input = sha?.ToArray() ?? new byte[0];
                byte[] digest;
                if(hmacKey != null)
                {
                    using(var h = new HMACSHA256(hmacKey))
                    {
                        digest = h.ComputeHash(input);
                    }
                }
                else
                {
                    using(var h = SHA256.Create())
                    {
                        digest = h.ComputeHash(input);
                    }
                }
                sha = null;
                hmacKey = null;
                tempKey = digest;
                return digest;
            }
            }
            return new byte[] { 0x03 };
        }

        private byte[] GenKey(byte mode, int slot)
        {
            slot &= 0xF;
            if((mode & 0x04) != 0)
            {
                // a new private key in the slot
                using(var ec = ECDsa.Create(ECCurve.NamedCurves.nistP256))
                {
                    var p = ec.ExportParameters(true);
                    Array.Clear(slots[slot], 0, slots[slot].Length);
                    Array.Copy(p.D, 0, slots[slot], 0, 32);
                    keyValid[slot] = true;
                    return p.Q.X.Concat(p.Q.Y).ToArray();
                }
            }
            using(var ec = KeyFromSlot(slot))
            {
                var p = ec.ExportParameters(false);
                return p.Q.X.Concat(p.Q.Y).ToArray();
            }
        }

        private ECDsa KeyFromSlot(int slot)
        {
            if(!keyValid[slot])
            {
                throw new InvalidOperationException($"slot {slot} has no private key");
            }
            var ec = ECDsa.Create(new ECParameters { Curve = ECCurve.NamedCurves.nistP256, D = slots[slot].Take(32).ToArray() });
            return ec;
        }

        // zone: 0 config, 1 OTP, 2 data; bit 7: 32 bytes. Address: config/OTP words (block << 3 | word), data: slot << 3 |
        // block << 8 | word
        private int Locate(int zone, int address, out byte[] area)
        {
            switch(zone & 3)
            {
            case 0:
                area = config;
                return ((address >> 3) & 0x1F) * 32 + (address & 7) * 4;
            case 1:
                area = otp;
                return ((address >> 3) & 0x1F) * 32 + (address & 7) * 4;
            default:
                var slot = (address >> 3) & 0xF;
                area = slots[slot];
                return ((address >> 8) & 0xFF) * 32 + (address & 7) * 4;
            }
        }

        private byte[] ReadZone(byte zone, int address)
        {
            var length = (zone & 0x80) != 0 ? 32 : 4;
            var offset = Locate(zone, address, out var area);
            if((zone & 0x80) != 0)
            {
                offset &= ~31;
            }
            var r = new byte[length];
            for(var i = 0; i < length; i++)
            {
                r[i] = offset + i < area.Length ? area[offset + i] : (byte)0;
            }
            return r;
        }

        private byte WriteZone(byte zone, int address, byte[] data)
        {
            var length = (zone & 0x80) != 0 ? 32 : 4;
            if((zone & 3) == 0 && ConfigLocked)
            {
                return 0x0F;
            }
            var offset = Locate(zone, address, out var area);
            if((zone & 0x80) != 0)
            {
                offset &= ~31;
            }
            for(var i = 0; i < length && i < data.Length; i++)
            {
                // the serial number, revision and lock bytes are read-only through Write
                var pos = offset + i;
                if(area == config && (pos < 16 || pos == 86 || pos == 87))
                {
                    continue;
                }
                if(pos < area.Length)
                {
                    area[pos] = data[i];
                }
            }
            if((zone & 3) == 2)
            {
                keyValid[(address >> 3) & 0xF] = true;
            }
            return 0x00;
        }

        private void Answer(byte[] data)
        {
            var r = new byte[data.Length + 3];
            r[0] = (byte)r.Length;
            Array.Copy(data, 0, r, 1, data.Length);
            var crc = Crc16(r.Take(r.Length - 2).ToArray());
            r[r.Length - 2] = (byte)crc;
            r[r.Length - 1] = (byte)(crc >> 8);
            response = r;
            readPos = 0;
        }

        private static int Crc16(byte[] data)
        {
            var crc = 0;
            foreach(var b in data)
            {
                for(var shift = 1; shift < 0x100; shift <<= 1)
                {
                    var dataBit = (b & shift) != 0 ? 1 : 0;
                    var crcBit = (crc >> 15) & 1;
                    crc = (crc << 1) & 0xFFFF;
                    if(dataBit != crcBit)
                    {
                        crc ^= 0x8005;
                    }
                }
            }
            return crc;
        }

        private readonly byte[] revision;
        private readonly byte[] serial;
        private readonly byte[] config = new byte[128];
        private readonly byte[] otp = new byte[64];
        private readonly byte[][] slots = Enumerable.Range(0, 16).Select(i => new byte[i < 8 ? 36 : i == 8 ? 416 : 72]).ToArray();
        private readonly bool[] keyValid = new bool[16];
        private readonly RandomNumberGenerator rng = RandomNumberGenerator.Create();
        private byte[] response;
        private int readPos;
        private byte[] tempKey;
        private List<byte> sha;
        private byte[] hmacKey;
    }
}
