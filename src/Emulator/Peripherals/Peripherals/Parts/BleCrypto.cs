//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Linq;
using System.Security.Cryptography;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// Bluetooth LE security functions (Core Vol 3 Part H 2.2): AES-128 (e), AES-CMAC, the LE Secure Connections
    /// functions f4, f5, f6, g2, and P-256 key pairs with Diffie-Hellman. Values are most significant byte first, as in
    /// the specification; SMP PDUs and HCI carry them least significant byte first (<see cref="Reverse"/>).
    /// </summary>
    public static class BleCrypto
    {
        public static byte[] Reverse(byte[] b) => b.Reverse().ToArray();

        public static byte[] E(byte[] key, byte[] plaintext)
        {
            using(var aes = Aes.Create())
            {
                aes.Key = key;
                return aes.EncryptEcb(plaintext, PaddingMode.None);
            }
        }

        public static byte[] Cmac(byte[] key, byte[] message)
        {
            var l = E(key, new byte[16]);
            var k1 = ShiftLeft(l);
            if((l[0] & 0x80) != 0)
            {
                k1[15] ^= 0x87;
            }
            var k2 = ShiftLeft(k1);
            if((k1[0] & 0x80) != 0)
            {
                k2[15] ^= 0x87;
            }
            var n = Math.Max(1, (message.Length + 15) / 16);
            var complete = message.Length > 0 && message.Length % 16 == 0;
            var last = new byte[16];
            for(var i = 0; i < 16; i++)
            {
                var index = (n - 1) * 16 + i;
                if(complete)
                {
                    last[i] = (byte)(message[index] ^ k1[i]);
                }
                else
                {
                    var b = index < message.Length ? message[index] : index == message.Length ? (byte)0x80 : (byte)0;
                    last[i] = (byte)(b ^ k2[i]);
                }
            }
            var x = new byte[16];
            for(var block = 0; block < n - 1; block++)
            {
                for(var i = 0; i < 16; i++)
                {
                    x[i] ^= message[block * 16 + i];
                }
                x = E(key, x);
            }
            for(var i = 0; i < 16; i++)
            {
                x[i] ^= last[i];
            }
            return E(key, x);
        }

        public static byte[] F4(byte[] u, byte[] v, byte[] x, byte z) => Cmac(x, u.Concat(v).Concat(new[] { z }).ToArray());

        public static void F5(byte[] w, byte[] n1, byte[] n2, byte[] a1, byte[] a2, out byte[] macKey, out byte[] ltk)
        {
            var t = Cmac(Salt, w);
            byte[] M(byte counter) => new[] { counter }.Concat(KeyId).Concat(n1).Concat(n2).Concat(a1).Concat(a2).Concat(new byte[] { 0x01, 0x00 }).ToArray();
            macKey = Cmac(t, M(0));
            ltk = Cmac(t, M(1));
        }

        public static byte[] F6(byte[] w, byte[] n1, byte[] n2, byte[] r, byte[] ioCap, byte[] a1, byte[] a2) =>
            Cmac(w, n1.Concat(n2).Concat(r).Concat(ioCap).Concat(a1).Concat(a2).ToArray());

        public static uint G2(byte[] u, byte[] v, byte[] x, byte[] y)
        {
            var m = Cmac(x, u.Concat(v).Concat(y).ToArray());
            return (uint)(m[12] << 24 | m[13] << 16 | m[14] << 8 | m[15]);
        }

        /// <summary>56-bit address for f5/f6: type, then the address most significant byte first ("C0:FF:EE:..").</summary>
        public static byte[] Address(string address, byte type = 0) =>
            new[] { type }.Concat(address.Split(':').Select(x => Convert.ToByte(x, 16))).ToArray();

        /// <summary>A new P-256 key pair; X and Y most significant byte first.</summary>
        public static ECDiffieHellman NewKey(out byte[] x, out byte[] y)
        {
            var key = ECDiffieHellman.Create(ECCurve.NamedCurves.nistP256);
            var p = key.ExportParameters(false);
            x = p.Q.X;
            y = p.Q.Y;
            return key;
        }

        /// <summary>DHKey: the X coordinate of the shared point, most significant byte first.</summary>
        public static byte[] DhKey(ECDiffieHellman local, byte[] remoteX, byte[] remoteY)
        {
            using(var remote = ECDiffieHellman.Create(new ECParameters { Curve = ECCurve.NamedCurves.nistP256, Q = new ECPoint { X = remoteX, Y = remoteY } }))
            {
                return local.DeriveRawSecretAgreement(remote.PublicKey);
            }
        }

        private static byte[] ShiftLeft(byte[] b)
        {
            var r = new byte[b.Length];
            for(var i = 0; i < b.Length; i++)
            {
                r[i] = (byte)(b[i] << 1 | (i + 1 < b.Length ? b[i + 1] >> 7 : 0));
            }
            return r;
        }

        private static readonly byte[] Salt = { 0x6C, 0x88, 0x83, 0x91, 0xAA, 0xF5, 0xA5, 0x38, 0x60, 0x37, 0x0B, 0xDB, 0x5A, 0x60, 0x83, 0xBE };
        private static readonly byte[] KeyId = { 0x62, 0x74, 0x6C, 0x65 };
    }
}
