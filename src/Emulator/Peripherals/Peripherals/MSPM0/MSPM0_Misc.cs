//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Security.Cryptography;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.MSPM0
{
    /// <summary>
    /// CRC (SLAU846 chapter 14): CRCCTRL POLYSIZE (CRC16-CCITT 0x1021 or CRC32-ISO3309 0x04C11DB7,
    /// final XOR 0), BITREVERSE (input bytes and the output are bit reversed), INPUT_ENDIANNESS (big:
    /// half-word/word inputs byte swapped), OUTPUT_BYTESWAP. CRCSEED loads the CRC (byte swapped in
    /// big endian mode). CRCIN (and the 512-word CRCIN_IDX alias at 0x1800) take 8/16/32-bit
    /// writes; bytes are processed lowest address first, each byte MSB first (or LSB first with
    /// BITREVERSE). CRCOUT reads the result. Without <c>crc32</c> (MSPM0C, CRC_SYS_CRC32_ENABLE 0) the
    /// unit is CRC16 only.
    /// </summary>
    public class MSPM0_CRC : MSPM0_Peripheral
    {
        public MSPM0_CRC(IMachine machine, bool crc32 = true) : base(machine, 0x2000, 1)
        {
            this.crc32 = crc32;
            Reset();
        }

        public override void WriteByte(long offset, byte value)
        {
            if(IsInput(offset))
            {
                Feed(value);
                return;
            }
            base.WriteByte(offset, value);
        }

        public override void WriteWord(long offset, ushort value)
        {
            if(IsInput(offset))
            {
                var v = Big ? (ushort)((value >> 8) | (value << 8)) : value;
                Feed((byte)v);
                Feed((byte)(v >> 8));
                return;
            }
            base.WriteWord(offset, value);
        }

        protected override void ResetRegisters()
        {
            ctrl = 0;
            crc = 0;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1004: return clksel;
            case 0x1100: return ctrl;
            case 0x110C: return Output;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            if(IsInput(offset))
            {
                var v = Big ? SwapBytes(value) : value;
                for(var k = 0; k < 4; k++)
                {
                    Feed((byte)(v >> (8 * k)));
                }
                return;
            }
            switch(offset)
            {
            case 0x1004: clksel = value; break;
            case 0x1100: ctrl = value & 0x17; break;
            case 0x1104:
                var seed = Big ? SwapBytes(value) : value;
                if(!Wide)
                {
                    seed = Big ? (value >> 8 & 0xFF) | ((value & 0xFF) << 8) : value & 0xFFFF;
                }
                crc = Bit(ctrl, 1) ? Reverse(seed, Wide ? 32 : 16) : seed;
                break;
            }
        }

        private static bool IsInput(long offset) => offset == 0x1108 || (offset >= 0x1800 && offset < 0x2000);
        private bool Wide => crc32 && !Bit(ctrl, 0);     // POLYSIZE: 0 CRC32, 1 CRC16
        private readonly bool crc32;
        private bool Big => Bit(ctrl, 2);

        private uint Output
        {
            get
            {
                var width = Wide ? 32 : 16;
                var v = Bit(ctrl, 1) ? Reverse(crc, width) : crc;
                if(Bit(ctrl, 4))
                {
                    v = Wide ? SwapBytes(v) : ((v >> 8) & 0xFF) | ((v & 0xFF) << 8);
                }
                return v;
            }
        }

        private void Feed(byte b)
        {
            if(Bit(ctrl, 1))
            {
                b = (byte)Reverse(b, 8);
            }
            if(Wide)
            {
                crc ^= (uint)b << 24;
                for(var i = 0; i < 8; i++)
                {
                    crc = (crc & 0x80000000) != 0 ? (crc << 1) ^ 0x04C11DB7 : crc << 1;
                }
            }
            else
            {
                crc ^= (uint)b << 8;
                for(var i = 0; i < 8; i++)
                {
                    crc = (crc & 0x8000) != 0 ? ((crc << 1) ^ 0x1021) & 0xFFFF : (crc << 1) & 0xFFFF;
                }
            }
        }

        private static uint SwapBytes(uint v) => (v >> 24) | ((v >> 8) & 0xFF00) | ((v << 8) & 0xFF0000) | (v << 24);

        private static uint Reverse(uint v, int bits)
        {
            var r = 0u;
            for(var i = 0; i < bits; i++)
            {
                if((v & (1u << i)) != 0)
                {
                    r |= 1u << (bits - 1 - i);
                }
            }
            return r;
        }

        private uint ctrl, crc, clksel;
    }

    /// <summary>
    /// MATHACL (SLAU846 chapter 10): CTL (FUNC, OPTYPE, QVAL, SFACTOR, SATEN, NUMITER), OP2, OP1
    /// (writing OP1 starts the function), RES1, RES2, STATUS (UF, OVF, ERR, BUSY), STATUSCLR.
    /// SINCOS (OP1 angle per unit SQ0.31: RES1 cos, RES2 sin), ATAN2 (OP1 x, OP2 y: RES1 angle per
    /// unit), DIV (OP1 dividend / OP2 divisor, signed or unsigned, QVAL fractional bits: RES1
    /// quotient truncated toward zero, RES2 remainder; divisor 0 sets ERR), SQRT (OP1 UQ2.30 scaled by
    /// 2^SFACTOR: RES1 UQ16.16), MPY32/SQUARE32 (RES1, scaled by 2^-QVAL; OVF/saturation),
    /// MPY64/SQUARE64 (64-bit product in RES2:RES1), MAC/SAC (RES2:RES1 += OP1 OP2 / OP1²).
    /// Results are exact (the CORDIC functions are computed in double precision, not by NUMITER
    /// iterations) and available at once.
    /// </summary>
    public class MSPM0_MATHACL : MSPM0_Peripheral
    {
        public MSPM0_MATHACL(IMachine machine) : base(machine, 0x2000, 1)
        {
            Reset();
        }

        protected override void ResetRegisters()
        {
            ctl = op1 = op2 = res1 = res2 = status = 0;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1100: return ctl;
            case 0x1118: return op2;
            case 0x111C: return op1;
            case 0x1120: return res1;
            case 0x1124: return res2;
            case 0x1130: return status;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1100: ctl = value & 0x1F7F1F3F; break;
            case 0x1118: op2 = value; break;
            case 0x111C: op1 = value; Compute(); break;
            case 0x1120: res1 = value; break;     // MAC accumulator preset
            case 0x1124: res2 = value; break;
            case 0x1140: status &= ~(value & 7); break;
            }
        }

        private void Compute()
        {
            var func = ctl & 0x1F;
            var signed = Bit(ctl, 5);
            var q = (int)((ctl >> 8) & 0x1F);
            var sat = Bit(ctl, 22);
            const double q31 = 2147483648.0;
            switch(func)
            {
            case 1: // SINCOS
            {
                var angle = (int)op1 / q31 * Math.PI;
                res1 = ToQ31(Math.Cos(angle));
                res2 = ToQ31(Math.Sin(angle));
                break;
            }
            case 2: // ATAN2
            {
                var x = (int)op1 / q31;
                var y = (int)op2 / q31;
                res1 = (x == 0 && y == 0) ? 0 : ToQ31(Math.Atan2(y, x) / Math.PI);
                break;
            }
            case 4: // DIV
                if(op2 == 0)
                {
                    status |= 4;
                    res1 = signed ? ((int)op1 < 0 ? 0x80000000u : 0x7FFFFFFFu) : 0xFFFFFFFFu;
                    break;
                }
                if(signed)
                {
                    var n = (long)(int)op1 << q;
                    var d = (long)(int)op2;
                    var quotient = n / d;
                    res1 = Saturate(quotient, true, sat);
                    res2 = (uint)(int)((long)(int)op1 % d);
                }
                else
                {
                    var n = (ulong)op1 << q;
                    var quotient = n / op2;
                    res1 = Saturate((long)Math.Min(quotient, (ulong)long.MaxValue), false, sat);
                    res2 = op1 % op2;
                }
                break;
            case 5: // SQRT
            {
                var sn = op1 / 1073741824.0;    // UQ2.30
                var sf = (int)((ctl >> 16) & 0x3F);
                if(sf >= 32)
                {
                    sf -= 64;
                }
                var v = Math.Sqrt(sn * Math.Pow(2, sf));
                res1 = (uint)Math.Min(0xFFFFFFFF, Math.Floor(v * 65536.0));
                break;
            }
            case 6: // MPY32
            case 7: // SQUARE32
            {
                var b = func == 7 ? op1 : op2;
                if(signed)
                {
                    var p = ((long)(int)op1 * (int)b) >> q;
                    res1 = Saturate(p, true, sat);
                }
                else
                {
                    var p = ((ulong)op1 * b) >> q;
                    res1 = Saturate((long)Math.Min(p, (ulong)long.MaxValue), false, sat);
                }
                break;
            }
            case 8: // MPY64
            case 9: // SQUARE64
            {
                var b = func == 9 ? op1 : op2;
                var p = signed ? (ulong)((long)(int)op1 * (int)b) : (ulong)op1 * b;
                res1 = (uint)p;
                res2 = (uint)(p >> 32);
                break;
            }
            case 10: // MAC
            case 11: // SAC
            {
                var b = func == 11 ? op1 : op2;
                var acc = ((ulong)res2 << 32) | res1;
                if(signed)
                {
                    var r = (long)acc + (long)(int)op1 * (int)b;
                    acc = (ulong)r;
                }
                else
                {
                    var add = (ulong)op1 * b;
                    if(acc + add < acc)
                    {
                        status |= 2;
                    }
                    acc += add;
                }
                res1 = (uint)acc;
                res2 = (uint)(acc >> 32);
                break;
            }
            }
        }

        private uint Saturate(long v, bool signed, bool sat)
        {
            if(signed)
            {
                if(v > int.MaxValue || v < int.MinValue)
                {
                    status |= 2;
                    if(sat)
                    {
                        return v > 0 ? 0x7FFFFFFFu : 0x80000000u;
                    }
                }
                return (uint)v;
            }
            if(v > uint.MaxValue)
            {
                status |= 2;
                if(sat)
                {
                    return 0xFFFFFFFF;
                }
            }
            return (uint)v;
        }

        private static uint ToQ31(double v)
        {
            var r = Math.Round(v * 2147483648.0);
            r = Math.Max(int.MinValue, Math.Min(int.MaxValue, r));
            return (uint)(int)r;
        }

        private uint ctl, op1, op2, res1, res2, status;
    }

    /// <summary>
    /// TRNG (SLAU846 chapter 16): CTL.CMD power off, digital/analog power-up self tests (they pass:
    /// CMD_DONE, TEST_RESULTS all ones) and normal mode, in which a 32-bit random word is captured
    /// every 32 x decimation samples (CTL.DECIM_RATE + 1, samples at the module clock / CLKDIVIDE,
    /// bounded to 1 us steps) into DATA_CAPTURE with IRQ_CAPTURED_RDY. Reading DATA_CAPTURE starts
    /// the next capture. Health tests never fail; the CPU_INT bits are HEALTH_FAIL 0, CMD_FAIL 1, CMD_DONE 2, CAPTURED_RDY 3. Random data from a seeded generator (<c>seed</c>).
    /// </summary>
    public class MSPM0_TRNG : MSPM0_Peripheral
    {
        public MSPM0_TRNG(IMachine machine, int seed = 0x5EED) : base(machine, 0x2000, 1)
        {
            random = new Random(seed);
            capture = new LimitTimer(machine.ClockSource, 1000000, this, "trng", limit: 32, direction: Direction.Ascending,
                workMode: WorkMode.OneShot, eventEnabled: true);
            capture.LimitReached += () =>
            {
                data = (uint)random.Next() ^ ((uint)random.Next() << 1);
                SetRaw(0, 1u << 3);             // IRQ_CAPTURED_RDY
            };
            Reset();
        }

        protected override void ResetRegisters()
        {
            ctl = 0;
            stat = 0;
            data = 0;
            clkdivide = 0;
            testResults = 0;
            capture.Enabled = false;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1100: return ctl;
            case 0x1104: return stat;
            case 0x1108:
            {
                var v = data;
                if((ctl & 3) == 3)
                {
                    StartCapture();
                }
                return v;
            }
            case 0x110C: return testResults;
            case 0x1110: return clkdivide;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1100:
                ctl = value & 0x001F0703;
                var cmd = ctl & 3;
                stat = (stat & ~0x300u) | (cmd << 8);
                if(cmd == 1 || cmd == 2)
                {
                    testResults = cmd == 1 ? 0xFFu : 0x1FFu;
                    SetRaw(0, 1u << 2);         // IRQ_CMD_DONE
                }
                if(cmd == 3)
                {
                    SetRaw(0, 1u << 2);
                    StartCapture();
                }
                else if(cmd == 0)
                {
                    capture.Enabled = false;
                }
                break;
            case 0x1110: clkdivide = value & 7; break;
            }
        }

        private void StartCapture()
        {
            var decim = ((ctl >> 8) & 7) + 1;
            capture.Limit = 32 * decim;
            capture.Value = 0;
            capture.Enabled = true;
        }

        private readonly Random random;
        private readonly LimitTimer capture;
        private uint ctl, stat, data, clkdivide, testResults;
    }

    /// <summary>
    /// AES accelerator (SLAU846 chapter 12, MSP AES256 style): AESACTL0 (OPx: 0 encrypt, 1
    /// decrypt with the last round key, 2 key expansion, 3 decrypt with the first round key; KLx
    /// 128/192/256-bit keys; CMx cipher mode for AESCMEN block-count operation: ECB, CBC, OFB, CFB;
    /// SWRST; ERRFG), AESACTL1.BLKCNT, AESASTAT (BUSY, KEYWR, DINWR, DOUTRD, counters). The key is
    /// written as 32-bit words to AESAKEY, data to AESADIN (starts the operation after 16 bytes),
    /// AESAXDIN (XORed with the state, then starts) or AESAXIN (XORed, no start); AESADOUT returns
    /// the state. Bytes are taken lowest address first. CPU_INT AESRDY (bit 0) when done.
    /// Operations finish at once. Not modelled: the AESCMEN block-count cipher modes driven by the
    /// DMA triggers.
    /// </summary>
    public class MSPM0_AES : MSPM0_Peripheral
    {
        public MSPM0_AES(IMachine machine) : base(machine, 0x2000, 1)
        {
            Reset();
        }

        protected override void ResetRegisters()
        {
            ctl0 = ctl1 = 0;
            Array.Clear(key, 0, key.Length);
            Array.Clear(state, 0, 16);
            Array.Clear(din, 0, 16);
            keyCount = dinCount = doutCount = 0;
            keyLoaded = false;
            mode = DataMode.Plain;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1100: return ctl0;
            case 0x1104: return ctl1;
            case 0x1108:
                return (keyLoaded ? 2u : 0) | (dinCount == 16 ? 4u : 0) | (doutCount == 16 ? 8u : 0)
                    | ((uint)Math.Min(15, keyCount / 2) << 4) | ((uint)Math.Min(15, dinCount) << 8) | ((uint)Math.Min(15, doutCount) << 12);
            case 0x1114:
            {
                var v = 0u;
                for(var k = 0; k < 4; k++)
                {
                    v |= (uint)state[(doutCount + k) % 16] << (8 * k);
                }
                doutCount = Math.Min(16, doutCount + 4);
                return v;
            }
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1100:
                if(Bit(value, 7))
                {
                    var keep = ctl0 & ~0x80u;
                    ResetRegisters();
                    ctl0 = keep;
                    return;
                }
                ctl0 = value & 0x9B6F;
                keyCount = 0;
                break;
            case 0x1104: ctl1 = value & 0xFF; break;
            case 0x110C:
                for(var k = 0; k < 4 && keyCount < KeyBytes; k++)
                {
                    key[keyCount++] = (byte)(value >> (8 * k));
                }
                if(keyCount >= KeyBytes)
                {
                    keyLoaded = true;
                    if((ctl0 & 3) == 2)
                    {
                        Done();                 // key expansion: "decrypt key" ready
                    }
                }
                break;
            case 0x1110: Data(value, DataMode.Plain); break;
            case 0x1118: Data(value, DataMode.XorStart); break;
            case 0x111C: Data(value, DataMode.XorOnly); break;
            }
        }

        private enum DataMode
        {
            Plain,
            XorStart,
            XorOnly
        }

        private int KeyBytes => ((ctl0 >> 2) & 3) == 0 ? 16 : ((ctl0 >> 2) & 3) == 1 ? 24 : 32;

        private void Data(uint value, DataMode m)
        {
            if(dinCount == 0 || dinCount == 16)
            {
                dinCount = 0;
                mode = m;
            }
            for(var k = 0; k < 4; k++)
            {
                din[dinCount++] = (byte)(value >> (8 * k));
            }
            if(dinCount < 16)
            {
                return;
            }
            if(mode == DataMode.XorOnly)
            {
                for(var i = 0; i < 16; i++)
                {
                    state[i] ^= din[i];
                }
                doutCount = 0;
                return;
            }
            var input = new byte[16];
            for(var i = 0; i < 16; i++)
            {
                input[i] = mode == DataMode.XorStart ? (byte)(state[i] ^ din[i]) : din[i];
            }
            var encrypt = (ctl0 & 3) == 0;
            var k2 = new byte[KeyBytes];
            Array.Copy(key, k2, KeyBytes);
            using(var aes = Aes.Create())
            {
                aes.Key = k2;
                aes.Mode = CipherMode.ECB;
                aes.Padding = PaddingMode.None;
                using(var t = encrypt ? aes.CreateEncryptor() : aes.CreateDecryptor())
                {
                    t.TransformBlock(input, 0, 16, state, 0);
                }
            }
            doutCount = 0;
            Done();
        }

        private void Done()
        {
            SetRaw(0, 1);
        }

        private uint ctl0, ctl1;
        private readonly byte[] key = new byte[32], state = new byte[16], din = new byte[16];
        private int keyCount, dinCount, doutCount;
        private bool keyLoaded;
        private DataMode mode;
    }

    /// <summary>
    /// Window watchdog (SLAU846 chapter 41): WWDTCTL0 (key 0xC9; the first write starts it and
    /// locks the register: CLKDIV, PER = 2^25, 2^21, 2^18, 2^15, 2^12, 2^10, 2^8, 2^6 LFCLK / (CLKDIV+1)
    /// counts, WINDOW0/1 closed-window percentages, MODE watchdog or interval timer, STISM),
    /// WWDTCTL1 (key 0xBE, WINSEL), WWDTCNTRST (0xA7 restarts), WWDTSTAT.RUN. Watchdog mode: expiry,
    /// a restart in the closed window, a wrong restart value or a bad key reset the device
    /// (RSTCAUSE WWDTn); interval mode raises INTTIM (CPU_INT bit 0) every period.
    /// </summary>
    public class MSPM0_WWDT : MSPM0_Peripheral
    {
        public MSPM0_WWDT(IMachine machine, int instance = 0) : base(machine, 0x2000, 0)
        {
            this.instance = instance;
            timer = new LimitTimer(machine.ClockSource, 32768, this, "wwdt", limit: 1, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            timer.LimitReached += Expired;
            Reset();
        }

        protected override void ResetRegisters()
        {
            ctl0 = 0x40;    // PER 4 (2^12) at reset
            ctl1 = 0;
            running = false;
            timer.Enabled = false;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1100: return ctl0;
            case 0x1104: return ctl1;
            case 0x110C: return running ? 1u : 0u;
            default: return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1100:
                if((value >> 24) != 0xC9 || running)
                {
                    Violation("WWDTCTL0 write");
                    return;
                }
                ctl0 = value & 0x00037777;
                running = true;
                Restart();
                break;
            case 0x1104:
                if((value >> 24) != 0xBE)
                {
                    Violation("WWDTCTL1 key");
                    return;
                }
                ctl1 = value & 1;
                break;
            case 0x1108:
                if(value != 0xA7)
                {
                    Violation("restart value");
                    return;
                }
                if(running && !Bit(ctl0, 16))
                {
                    SyncTime();
                    if(timer.Value < ClosedCounts)
                    {
                        Violation("restart in the closed window");
                        return;
                    }
                }
                Restart();
                break;
            }
        }

        private static readonly int[] periodBits = { 25, 21, 18, 15, 12, 10, 8, 6 };
        private static readonly double[] windows = { 0, 0.125, 0.1875, 0.25, 0.5, 0.75, 0.8125, 0.875 };

        private ulong PeriodCounts => 1UL << periodBits[(ctl0 >> 4) & 7];
        private ulong ClosedCounts => (ulong)(PeriodCounts * windows[Bit(ctl1, 0) ? (ctl0 >> 12) & 7 : (ctl0 >> 8) & 7]);

        private void Restart()
        {
            if(!running)
            {
                return;
            }
            timer.Frequency = (ulong)Math.Max(1, (Clocks?.LFCLK ?? 32768) / ((ctl0 & 7) + 1));
            timer.Limit = PeriodCounts;
            timer.Value = 0;
            timer.Enabled = true;
        }

        private void Expired()
        {
            if(Bit(ctl0, 16))
            {
                SetRaw(0, 1);       // interval timer
                return;
            }
            Violation("timeout");
        }

        private void Violation(string why)
        {
            this.Log(LogLevel.Info, "WWDT{0} violation ({1}): device reset", instance, why);
            timer.Enabled = false;
            running = false;
            if(Context.Clocks is MSPM0_SYSCTL sysctl)
            {
                sysctl.SetResetCause(instance == 0 ? 0x0Eu : 0x13u);
            }
            machine.RequestReset();
        }

        private void SyncTime()
        {
            if(machine.SystemBus.TryGetCurrentCPU(out var c) && c is Antmicro.Renode.Peripherals.CPU.BaseCPU b && b.OnPossessedThread)
            {
                b.SyncTime();
            }
        }

        private readonly int instance;
        private readonly LimitTimer timer;
        private uint ctl0, ctl1;
        private bool running;
    }

    /// <summary>
    /// RTC (SLAU846 chapter 39, RTC_B): calendar SEC, MIN, HOUR, DAY (DOW, DOM), MON, YEAR in binary
    /// or BCD (CTL.RTCBCD), counting once per second of LFCLK while CLKCTL.MODCLKEN; leap years.
    /// Alarms A1/A2 (minute, hour, day of week, day of month with enable bits; all enabled fields
    /// must match, once at the start of the minute), time event RTCTEV (minute, hour, midnight, noon
    /// per CTL.RTCTEVTX), prescale interrupts RT0PS (2^(n+1)/32768 s), RT1PS (2^(n+1)/128 s),
    /// RTCRDY each second. CPU_INT: RTCRDY 0, RTCTEV 1, RTCA1 2, RTCA2 3, RT0PS 4, RT1PS 5, RT2PS 6.
    /// Calibration, temperature compensation and time stamps are stored only.
    /// </summary>
    public class MSPM0_RTC : MSPM0_Peripheral
    {
        public MSPM0_RTC(IMachine machine) : base(machine, 0x2000, 0)
        {
            seconds = new LimitTimer(machine.ClockSource, 32768, this, "rtc", limit: 32768, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            seconds.LimitReached += Tick;
            ps0 = new LimitTimer(machine.ClockSource, 32768, this, "rt0ps", limit: 8, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            ps0.LimitReached += () => SetRaw(0, 1u << 4);
            ps1 = new LimitTimer(machine.ClockSource, 128, this, "rt1ps", limit: 2, direction: Direction.Ascending,
                workMode: WorkMode.Periodic, eventEnabled: true);
            ps1.LimitReached += () => SetRaw(0, 1u << 5);
            Reset();
        }

        protected override void ResetRegisters()
        {
            clkctl = ctl = psctl = extpsctl = cal = tcmp = 0;
            sec = min = hour = dow = 0;
            dom = 1;
            mon = 1;
            year = 0;
            Array.Clear(alarm, 0, alarm.Length);
            seconds.Enabled = ps0.Enabled = ps1.Enabled = false;
        }

        protected override uint ReadRegister(long offset)
        {
            switch(offset)
            {
            case 0x1100: return clkctl;
            case 0x1108: return ctl;
            case 0x110C: return 1;      // RTCRDY: values are always stable
            case 0x1110: return cal;
            case 0x1114: return tcmp;
            case 0x1118: return Bcd ? ToBcd(sec) << 8 : sec;
            case 0x111C: return Bcd ? ToBcd(min) << 8 : min;
            case 0x1120: return Bcd ? ToBcd(hour) << 8 : hour;
            case 0x1124: return dow | (Bcd ? ToBcd(dom) << 16 : dom << 8);
            case 0x1128: return Bcd ? ToBcd(mon) << 8 : mon;
            case 0x112C: return Bcd ? YearBcd() << 16 : year;
            case 0x1148: return psctl;
            case 0x114C: return extpsctl;
            default:
                if(offset >= 0x1130 && offset < 0x1148)
                {
                    return alarm[(offset - 0x1130) / 4];
                }
                return 0;
            }
        }

        protected override void WriteRegister(long offset, uint value)
        {
            switch(offset)
            {
            case 0x1100:
                clkctl = value & 0x80000000;
                Update();
                break;
            case 0x1108: ctl = value & 0x83; break;
            case 0x1110: cal = value; break;
            case 0x1114: tcmp = value; break;
            case 0x1118: sec = Bcd ? FromBcd(value >> 8) : value & 0x3F; break;
            case 0x111C: min = Bcd ? FromBcd(value >> 8) : value & 0x3F; break;
            case 0x1120: hour = Bcd ? FromBcd(value >> 8) : value & 0x1F; break;
            case 0x1124:
                dow = value & 7;
                dom = Bcd ? FromBcd(value >> 16) : (value >> 8) & 0x1F;
                break;
            case 0x1128: mon = Bcd ? FromBcd(value >> 8) : value & 0xF; break;
            case 0x112C: year = Bcd ? FromBcd((value >> 16) & 0xF) + 10 * FromBcd((value >> 20) & 0xF) + 100 * FromBcd((value >> 24) & 0xF) + 1000 * FromBcd((value >> 28) & 7) : value & 0xFFF; break;
            case 0x1148: psctl = value & 0x001D001D; Update(); break;
            case 0x114C: extpsctl = value & 0xD; break;
            default:
                if(offset >= 0x1130 && offset < 0x1148)
                {
                    alarm[(offset - 0x1130) / 4] = value;
                }
                break;
            }
        }

        private bool Bcd => Bit(ctl, 7);

        private void Update()
        {
            var on = Bit(clkctl, 31);
            seconds.Enabled = on;
            if(on && Bit(psctl, 0))
            {
                ps0.Limit = 1UL << (int)(((psctl >> 2) & 7) + 1);
                ps0.Enabled = true;
            }
            else
            {
                ps0.Enabled = false;
            }
            if(on && Bit(psctl, 16))
            {
                ps1.Limit = 1UL << (int)(((psctl >> 18) & 7) + 1);
                ps1.Enabled = true;
            }
            else
            {
                ps1.Enabled = false;
            }
        }

        private void Tick()
        {
            var oldHour = hour;
            sec++;
            var minuteChanged = false;
            if(sec >= 60)
            {
                sec = 0;
                min++;
                minuteChanged = true;
                if(min >= 60)
                {
                    min = 0;
                    hour++;
                    if(hour >= 24)
                    {
                        hour = 0;
                        dow = (dow + 1) % 7;
                        dom++;
                        if(dom > DaysInMonth())
                        {
                            dom = 1;
                            mon++;
                            if(mon > 12)
                            {
                                mon = 1;
                                year++;
                            }
                        }
                    }
                }
            }
            SetRaw(0, 1);       // RTCRDY
            if(minuteChanged)
            {
                var ev = ctl & 3;
                if(ev == 0 || (ev == 1 && hour != oldHour) || (ev == 2 && hour == 0 && min == 0) || (ev == 3 && hour == 12 && min == 0))
                {
                    SetRaw(0, 2);
                }
                for(var a = 0; a < 2; a++)
                {
                    if(AlarmMatches(a))
                    {
                        SetRaw(0, 1u << (2 + a));
                    }
                }
            }
        }

        private bool AlarmMatches(int a)
        {
            var amin = alarm[3 * a];
            var ahour = alarm[3 * a + 1];
            var aday = alarm[3 * a + 2];
            var any = false;
            bool Field(uint reg, uint value, int binMask, int enBin, int enBcd, int bcdShift)
            {
                if(Bcd)
                {
                    if(!Bit(reg, enBcd))
                    {
                        return true;
                    }
                    any = true;
                    return FromBcd(reg >> bcdShift) == value;
                }
                if(!Bit(reg, enBin))
                {
                    return true;
                }
                any = true;
                return (reg & (uint)binMask) == value;
            }
            var ok = Field(amin, min, 0x3F, 7, 15, 8) && Field(ahour, hour, 0x1F, 7, 15, 8);
            if(Bit(aday, 7))
            {
                any = true;
                ok &= (aday & 7) == dow;
            }
            if(Bcd ? Bit(aday, 23) : Bit(aday, 15))
            {
                any = true;
                ok &= (Bcd ? FromBcd(aday >> 16) : (aday >> 8) & 0x1F) == dom;
            }
            return any && ok;
        }

        private uint DaysInMonth()
        {
            switch(mon)
            {
            case 2: return (year % 4 == 0 && (year % 100 != 0 || year % 400 == 0)) ? 29u : 28u;
            case 4: case 6: case 9: case 11: return 30;
            default: return 31;
            }
        }

        private static uint ToBcd(uint v) => ((v / 10) << 4) | (v % 10);
        private static uint FromBcd(uint v) => ((v >> 4) & 0xF) * 10 + (v & 0xF);
        private uint YearBcd() => (year % 10) | (((year / 10) % 10) << 4) | (((year / 100) % 10) << 8) | ((year / 1000) << 12);

        private readonly LimitTimer seconds, ps0, ps1;
        private uint clkctl, ctl, psctl, extpsctl, cal, tcmp, sec, min, hour, dow, dom, mon, year;
        private readonly uint[] alarm = new uint[6];
    }
}
