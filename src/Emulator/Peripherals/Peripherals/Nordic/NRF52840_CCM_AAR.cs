//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Security.Cryptography;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// nRF52840 CCM and AAR, sharing the 0x4000F000 instance (ENABLE = 2: CCM, ENABLE = 3: AAR).
    /// <para>CCM: Bluetooth LE AES-CCM (4-byte MIC). CNFPTR points to { KEY[16], PKTCTR[8] (39-bit counter),
    /// DIRECTION (bit 0), IV[8] }. Packets are { S0, LENGTH, S1, payload }. KSGEN raises ENDKSGEN (and starts CRYPT
    /// with the ENDKSGEN_CRYPT short); CRYPT encrypts (MODE.MODE = 0: LENGTH grows by 4 for the MIC) or decrypts
    /// and checks the MIC (MODE.MODE = 1: MICSTATUS = 1 when it matches), then raises ENDCRYPT. The nonce is
    /// PKTCTR (5 octets, LSB first) with DIRECTION in bit 7 of octet 4, followed by the IV; the additional data is
    /// S0 masked with 0xE3. Empty payloads are copied unencrypted, as the Link Layer requires. The counter is not
    /// incremented by the hardware (software does it, as on the chip).</para>
    /// <para>AAR: resolves the resolvable private address at ADDRPTR + 3 (the address field of a packet) against
    /// NIRK identity resolving keys at IRKPTR: hash == ah(IRK, prand). RESOLVED with STATUS = index of the
    /// matching key, or NOTRESOLVED; END follows either.</para>
    /// </summary>
    public class NRF52840_CCM_AAR : NRF52_Base
    {
        public NRF52840_CCM_AAR(IMachine machine) : base(machine)
        {
            Reset();
        }

        protected override void ResetValues()
        {
            W(0x504, 0x01000001); // MODE: decryption, 1 Mbit, default length
            W(0x518, 0xFB);       // MAXPACKETSIZE
        }

        protected override void OnTask(long offset)
        {
            var mode = R(Enable) & 3;
            if(mode == 2)
            {
                CcmTask(offset);
            }
            else if(mode == 3)
            {
                AarTask(offset);
            }
        }

        protected override void OnShorts(long eventOffset)
        {
            if((R(Enable) & 3) == 2 && eventOffset == 0x100 && Short(0)) // ENDKSGEN_CRYPT
            {
                CcmTask(0x4);
            }
        }

        private void CcmTask(long offset)
        {
            switch(offset)
            {
            case 0x0: // KSGEN
                Later(2, () => RaiseEvent(0x100));
                break;
            case 0x4: // CRYPT
                Crypt();
                break;
            case 0x8: // STOP
                token++;
                break;
            }
        }

        private void Crypt()
        {
            var cnf = new byte[33];
            sysbus.ReadBytes(R(0x508), cnf.Length, cnf, 0);
            var key = new byte[16];
            Array.Copy(cnf, 0, key, 0, 16);
            var nonce = new byte[13];
            Array.Copy(cnf, 16, nonce, 0, 5);
            nonce[4] &= 0x7F;
            if((cnf[24] & 1) != 0)
            {
                nonce[4] |= 0x80;
            }
            Array.Copy(cnf, 25, nonce, 5, 8);

            var inPtr = (ulong)R(0x50C);
            var outPtr = (ulong)R(0x510);
            var header = new byte[3];
            sysbus.ReadBytes(inPtr, 3, header, 0);
            var length = header[1];
            var decrypt = (R(0x504) & 1) != 0;
            var aad = new[] { (byte)(header[0] & 0xE3) };
            byte[] output;
            if(length == 0 || (decrypt && length < 4))
            {
                // empty PDUs are not encrypted
                output = new byte[0];
                W(0x400, decrypt && length == 0 ? 1u : 0u);
            }
            else if(!decrypt)
            {
                var plain = new byte[length];
                sysbus.ReadBytes(inPtr + 3, length, plain, 0);
                var cipher = new byte[length];
                var tag = new byte[4];
                using(var ccm = new AesCcm(key))
                {
                    ccm.Encrypt(nonce, plain, cipher, tag, aad);
                }
                output = new byte[length + 4];
                Array.Copy(cipher, output, length);
                Array.Copy(tag, 0, output, length, 4);
                header[1] = (byte)(length + 4);
            }
            else
            {
                var cipher = new byte[length - 4];
                var tag = new byte[4];
                sysbus.ReadBytes(inPtr + 3, cipher.Length, cipher, 0);
                sysbus.ReadBytes(inPtr + 3 + (ulong)cipher.Length, 4, tag, 0);
                output = new byte[cipher.Length];
                var ok = true;
                try
                {
                    using(var ccm = new AesCcm(key))
                    {
                        ccm.Decrypt(nonce, cipher, tag, output, aad);
                    }
                }
                catch(CryptographicException)
                {
                    ok = false;
                }
                W(0x400, ok ? 1u : 0u);
                header[1] = (byte)(length - 4);
            }
            sysbus.WriteBytes(header, outPtr, 0, 3);
            if(output.Length > 0)
            {
                sysbus.WriteBytes(output, outPtr + 3, 0, output.Length);
            }
            // about 1 µs per byte at 1 Mbit on the air
            Later(Math.Max(2, output.Length), () => RaiseEvent(0x104));
        }

        private void AarTask(long offset)
        {
            if(offset == 0x8) // STOP
            {
                token++;
                return;
            }
            if(offset != 0x0) // START
            {
                return;
            }
            var address = new byte[6];
            sysbus.ReadBytes(R(0x510) + 3, 6, address, 0);
            var count = (int)(R(0x504) & 0x1F);
            var found = -1;
            for(var i = 0; i < count && found < 0; i++)
            {
                var irk = new byte[16];
                sysbus.ReadBytes(R(0x508) + (ulong)(16 * i), 16, irk, 0);
                if(Resolves(irk, address))
                {
                    found = i;
                }
            }
            Later(1 + count, () =>
            {
                if(found >= 0)
                {
                    W(0x400, (uint)found);
                    RaiseEvent(0x104); // RESOLVED
                }
                else
                {
                    RaiseEvent(0x108); // NOTRESOLVED
                }
                RaiseEvent(0x100); // END
            });
        }

        /// <summary>ah(k, r) of the Bluetooth Core specification: e(k, 0^104 || prand) mod 2^24, MSB-first blocks.</summary>
        private static bool Resolves(byte[] irk, byte[] address)
        {
            var block = new byte[16];
            block[13] = address[5];
            block[14] = address[4];
            block[15] = address[3];
            byte[] e;
            using(var aes = Aes.Create())
            {
                aes.Key = irk;
                e = aes.EncryptEcb(block, PaddingMode.None);
            }
            return e[15] == address[0] && e[14] == address[1] && e[13] == address[2];
        }

        private void Later(double microseconds, Action action)
        {
            var t = token;
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * microseconds, _ =>
            {
                if(t == token)
                {
                    action();
                }
            });
        }

        private int token;
    }
}
