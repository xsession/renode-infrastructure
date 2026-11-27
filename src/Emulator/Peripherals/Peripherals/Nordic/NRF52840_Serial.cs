//
// Copyright (c) 2026 embeddyn contributors
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//

using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Nordic
{
    /// <summary>
    /// One nRF52840 serial instance (0x40003000, 0x40004000, 0x40023000 or 0x4002F000) that is SPI, SPIM, SPIS,
    /// TWI, TWIM or TWIS depending on ENABLE (1, 7, 2, 5, 6, 9), as on the chip where these share the registers.
    /// An SPI device is attached with <c>@ spi0</c> (one per instance), I2C devices with <c>@ twi0 0xAddr</c>.
    /// <list type="bullet">
    /// <item>SPIM: EasyDMA transfer of max(TXD.MAXCNT, RXD.MAXCNT) bytes (ORC fills the transmit side), TXD/RXD.LIST
    /// array lists, STARTED/ENDTX/ENDRX/END/STOPPED, END_START short, transfer time from FREQUENCY. A connected
    /// PSEL.CSN (SPIM3) ends the device transaction after every transfer; with software CS, wire the CS GPIO
    /// output to input 0 of the instance (it ends the transaction when CS goes high).</item>
    /// <item>SPI (legacy): each TXD write transmits one byte, READY follows, RXD holds the received byte.</item>
    /// <item>TWIM: STARTTX/STARTRX with EasyDMA and repeated start between them, LASTTX/LASTRX with the
    /// LASTTX_STARTRX, LASTTX_SUSPEND, LASTTX_STOP, LASTRX_STARTTX, LASTRX_STOP shorts. An address with no device
    /// gives ERROR with ERRORSRC.ANACK, a device that throws on a write gives DNACK. STOP ends the transaction
    /// (FinishTransmission) and raises STOPPED. Transfer time from FREQUENCY (9 bit times per byte).</item>
    /// <item>TWI (legacy): byte-by-byte TXD/TXDSENT and RXD/RXDREADY with the BB event and the BB_SUSPEND / BB_STOP
    /// shorts; reading RXD receives the next byte.</item>
    /// <item>SPIS/TWIS: targets for another instance linked with <see cref="LinkTarget"/> (the samples' jumpers): SPIS
    /// semaphore (ACQUIRE/RELEASE/END_ACQUIRE), DEF/ORC, OVERREAD/OVERFLOW status; TWIS WRITE/READ, PREPARERX/
    /// PREPARETX with clock stretching until prepared, WRITE_SUSPEND/READ_SUSPEND, MATCH, ORC, OVERFLOW/OVERREAD.</item>
    /// </list>
    /// </summary>
    public class NRF52840_Serial : NRF52_Base, IGPIOReceiver,
        IPeripheralContainer<ISPIPeripheral, NullRegistrationPoint>,
        IPeripheralContainer<II2CPeripheral, NumberRegistrationPoint<int>>
    {
        public NRF52840_Serial(IMachine machine) : base(machine)
        {
            spi = new NullRegistrationPointContainerHelper<ISPIPeripheral>(machine, this);
            i2c = new SimpleContainerHelper<II2CPeripheral>(machine, this);
            Reset();
        }

        public override void Reset()
        {
            token++;
            twiState = TwiState.Idle;
            twiSuspended = false;
            currentI2C = null;
            legacyRx = 0;
            semaphore = 0;
            twisRxPrepared = twisTxPrepared = twisSuspended = false;
            targetActive = false;
            txBuffer.Clear();
            rxQueue.Clear();
            base.Reset();
        }

        public void Register(ISPIPeripheral peripheral, NullRegistrationPoint registrationPoint) => spi.Register(peripheral, registrationPoint);

        public void Unregister(ISPIPeripheral peripheral) => spi.Unregister(peripheral);

        public IEnumerable<NullRegistrationPoint> GetRegistrationPoints(ISPIPeripheral peripheral) => spi.GetRegistrationPoints(peripheral);

        IEnumerable<IRegistered<ISPIPeripheral, NullRegistrationPoint>> IPeripheralContainer<ISPIPeripheral, NullRegistrationPoint>.Children => spi.Children;

        public void Register(II2CPeripheral peripheral, NumberRegistrationPoint<int> registrationPoint) => i2c.Register(peripheral, registrationPoint);

        public void Unregister(II2CPeripheral peripheral) => i2c.Unregister(peripheral);

        public IEnumerable<NumberRegistrationPoint<int>> GetRegistrationPoints(II2CPeripheral peripheral) => i2c.GetRegistrationPoints(peripheral);

        IEnumerable<IRegistered<II2CPeripheral, NumberRegistrationPoint<int>>> IPeripheralContainer<II2CPeripheral, NumberRegistrationPoint<int>>.Children => i2c.Children;

        /// <summary>Chip-select input for software CS: the transaction ends when it goes high.</summary>
        public void OnGPIO(int number, bool value)
        {
            if(value && !csHigh)
            {
                spi.RegisteredPeripheral?.FinishTransmission();
            }
            csHigh = value;
        }

        /// <summary>SPI MOSI jumpered to MISO: with no device attached, SPIM/SPI receive what they send.</summary>
        public bool Loopback { get; set; }

        /// <summary>Wire this instance's bus to <paramref name="target"/> (another serial instance), as the jumpers
        /// of the nrfx TWIM-TWIS and SPIM-SPIS samples do: TWIM transfers to an address the target's TWIS answers
        /// to, and SPIM transfers, go to the target's TWIS/SPIS logic (buffers, semaphore, events).</summary>
        public void LinkTarget(NRF52840_Serial target)
        {
            linkedTarget = target;
        }

        /// <summary>Bytes moved on the bus since reset (both directions).</summary>
        public ulong BytesTransferred { get; private set; }

        private Mode CurrentMode => (Mode)(R(Enable) & 0xF);

        protected override bool TryRead(long offset, out uint value)
        {
            value = 0;
            switch(CurrentMode)
            {
            case Mode.Spi:
                if(offset == 0x518)
                {
                    value = legacyRx;
                    return true;
                }
                break;
            case Mode.Twi:
                if(offset == 0x518)
                {
                    value = legacyRx;
                    if(twiState == TwiState.Receiving && !twiSuspended)
                    {
                        ScheduleTwiByte();
                    }
                    return true;
                }
                break;
            case Mode.Spis:
                if(offset == 0x400)
                {
                    value = semaphore;
                    return true;
                }
                break;
            }
            return false;
        }

        /// <summary>SPIS side of a linked transfer: returns the bytes clocked out to the master.</summary>
        internal byte[] SpisExchange(byte[] fromMaster)
        {
            var result = new byte[fromMaster.Length];
            if(semaphore != 2)
            {
                // the CPU owns the buffers: the slave answers DEF and drops the data
                for(var i = 0; i < result.Length; i++)
                {
                    result[i] = (byte)R(0x55C);
                }
                return result;
            }
            var rxMax = (int)(R(0x538) & 0xFFFF);
            var txMax = (int)(R(0x548) & 0xFFFF);
            var rxN = Math.Min(rxMax, fromMaster.Length);
            if(rxN > 0)
            {
                sysbus.WriteBytes(fromMaster, R(0x534), 0, rxN);
            }
            var txData = new byte[txMax];
            if(txMax > 0)
            {
                sysbus.ReadBytes(R(0x544), txMax, txData, 0);
            }
            for(var i = 0; i < result.Length; i++)
            {
                result[i] = i < txMax ? txData[i] : (byte)R(0x5C0);
            }
            W(0x53C, (uint)rxN);
            W(0x54C, (uint)Math.Min(txMax, fromMaster.Length));
            // STATUS: OVERREAD (bit 0) when the master read past TXD.MAXCNT, OVERFLOW (bit 1) past RXD.MAXCNT
            W(0x440, R(0x440) | (fromMaster.Length > txMax ? 1u : 0u) | (fromMaster.Length > rxMax ? 2u : 0u));
            var t = token;
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1), _ =>
            {
                if(t != token)
                {
                    return;
                }
                semaphore = 0;
                RaiseEvent(0x110); // ENDRX
                RaiseEvent(0x104); // END
                if(Short(2)) // END_ACQUIRE
                {
                    semaphore = 1;
                    RaiseEvent(0x128);
                }
            });
            return result;
        }

        /// <summary>TWIS address match (0 or 1), or -1.</summary>
        internal int TwisMatch(int address)
        {
            if(CurrentMode != Mode.Twis)
            {
                return -1;
            }
            var config = R(0x594);
            for(var i = 0; i < 2; i++)
            {
                if((config & (1u << i)) != 0 && (R(0x588 + 4 * i) & 0x7F) == address)
                {
                    return i;
                }
            }
            return -1;
        }

        protected override void OnWrite(long offset, uint oldValue, uint value)
        {
            if(offset == Enable && (value & 0xF) == 0)
            {
                token++;
                twiState = TwiState.Idle;
                return;
            }
            if(offset == 0x51C)
            {
                if(CurrentMode == Mode.Spi)
                {
                    LegacySpiByte((byte)value);
                }
                else if(CurrentMode == Mode.Twi && twiState == TwiState.Transmitting)
                {
                    LegacyTwiTx((byte)value);
                }
            }
        }

        protected override void OnTask(long offset)
        {
            switch(CurrentMode)
            {
            case Mode.Spim:
                SpimTask(offset);
                break;
            case Mode.Twim:
                TwimTask(offset);
                break;
            case Mode.Twi:
                TwiTask(offset);
                break;
            case Mode.Spis:
                if(offset == 0x24) // ACQUIRE
                {
                    semaphore = 1;
                    RaiseEvent(0x128);
                }
                else if(offset == 0x28) // RELEASE
                {
                    semaphore = 2;
                }
                break;
            case Mode.Twis:
                switch(offset)
                {
                case 0x14: // STOP
                    twisRxPrepared = twisTxPrepared = false;
                    RaiseEvent(0x104);
                    break;
                case 0x1C: // SUSPEND
                    twisSuspended = true;
                    break;
                case 0x20: // RESUME
                    twisSuspended = false;
                    break;
                case 0x30: // PREPARERX
                    twisRxPrepared = true;
                    break;
                case 0x34: // PREPARETX
                    twisTxPrepared = true;
                    break;
                }
                break;
            case Mode.Spi:
                break;
            default:
                this.Log(LogLevel.Warning, "Task 0x{0:X} while disabled", offset);
                break;
            }
        }

        protected override void OnShorts(long eventOffset)
        {
            switch(CurrentMode)
            {
            case Mode.Spim:
                if(eventOffset == 0x118 && Short(17))
                {
                    SpimTask(0x10);
                }
                break;
            case Mode.Twim:
                if(eventOffset == 0x160) // LASTTX
                {
                    if(Short(7)) { TwimTask(0x0); }
                    if(Short(8)) { TwimTask(0x1C); }
                    if(Short(9)) { TwimTask(0x14); }
                }
                else if(eventOffset == 0x15C) // LASTRX
                {
                    if(Short(10)) { TwimTask(0x8); }
                    if(Short(12)) { TwimTask(0x14); }
                }
                break;
            }
        }

        private double BitTimeMicroseconds()
        {
            switch(R(0x524))
            {
            case 0x02000000: return 8;
            case 0x04000000: return 4;
            case 0x08000000: return 2;
            case 0x10000000: return 1;
            case 0x20000000: return 0.5;
            case 0x40000000: return 0.25;
            case 0x80000000: return 0.125;
            case 0x0A000000: return 1 / 16.0;
            case 0x14000000: return 1 / 32.0;
            default: return 0.25;
            }
        }

        private void SpimTask(long offset)
        {
            switch(offset)
            {
            case 0x10: // START
            {
                var txPtr = (ulong)R(0x544);
                var txMax = R(0x548) & 0xFFFF;
                var rxPtr = (ulong)R(0x534);
                var rxMax = R(0x538) & 0xFFFF;
                var count = Math.Max(txMax, rxMax);
                RaiseEvent(0x14C); // STARTED
                var tx = new byte[txMax];
                if(txMax > 0)
                {
                    sysbus.ReadBytes(txPtr, (int)txMax, tx, 0);
                }
                var orc = (byte)R(0x5C0);
                var rx = new byte[count];
                var device = spi.RegisteredPeripheral;
                var master = new byte[count];
                for(var i = 0; i < count; i++)
                {
                    master[i] = i < txMax ? tx[i] : orc;
                }
                if(linkedTarget != null && linkedTarget.CurrentMode == Mode.Spis)
                {
                    rx = linkedTarget.SpisExchange(master);
                }
                else
                {
                    for(var i = 0; i < count; i++)
                    {
                        rx[i] = device != null ? device.Transmit(master[i]) : Loopback ? master[i] : (byte)0;
                    }
                }
                if(device != null && HardwareCsn)
                {
                    device.FinishTransmission();
                }
                BytesTransferred += count;
                var t = token;
                machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * (Math.Max(1u, count) * 8 * BitTimeMicroseconds()), _ =>
                {
                    if(t != token)
                    {
                        return;
                    }
                    if(rxMax > 0)
                    {
                        sysbus.WriteBytes(rx, rxPtr, 0, (int)rxMax);
                    }
                    W(0x54C, txMax);
                    W(0x53C, rxMax);
                    if((R(0x550) & 3) == 1)
                    {
                        W(0x544, (uint)(txPtr + txMax));
                    }
                    if((R(0x540) & 3) == 1)
                    {
                        W(0x534, (uint)(rxPtr + rxMax));
                    }
                    RaiseEvent(0x120); // ENDTX
                    RaiseEvent(0x110); // ENDRX
                    RaiseEvent(0x118); // END
                });
                break;
            }
            case 0x14: // STOP
                RaiseEvent(0x104);
                break;
            }
        }

        private bool HardwareCsn => R(0x514) != 0 && (R(0x514) & 0x80000000) == 0;

        private void LegacySpiByte(byte value)
        {
            var device = spi.RegisteredPeripheral;
            legacyRx = device != null ? device.Transmit(value) : Loopback ? value : (byte)0;
            BytesTransferred++;
            var t = token;
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * (8 * BitTimeMicroseconds()), _ =>
            {
                if(t == token)
                {
                    RaiseEvent(0x108); // READY
                }
            });
        }

        private double TwiByteMicroseconds()
        {
            switch(R(0x524))
            {
            case 0x01980000: return 90;
            case 0x04000000: return 36;
            default: return 22.5;
            }
        }

        private bool AcquireDevice()
        {
            var address = (int)(R(0x588) & 0x7F);
            if(!i2c.TryGetByAddress(address, out currentI2C))
            {
                currentI2C = null;
                W(0x4C4, R(0x4C4) | 0x2); // ANACK
                return false;
            }
            return true;
        }

        private void TwimTask(long offset)
        {
            switch(offset)
            {
            case 0x8: // STARTTX
            {
                RaiseEvent(0x150); // TXSTARTED
                var max = R(0x548) & 0xFFFF;
                var ptr = (ulong)R(0x544);
                var data = new byte[max];
                if(max > 0)
                {
                    sysbus.ReadBytes(ptr, (int)max, data, 0);
                }
                var t = token;
                if(LinkedTwis() != null)
                {
                    // every STARTTX sends a (repeated) START and the address, also after LASTTX_SUSPEND (TXTX)
                    twimSuspended = false;
                    TwisWrite(data, ptr, t, false);
                    break;
                }
                machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * (TwiByteMicroseconds() * (max + 1)), _ =>
                {
                    if(t != token)
                    {
                        return;
                    }
                    if(!AcquireDevice())
                    {
                        W(0x54C, 0);
                        RaiseEvent(0x124); // ERROR
                        return;
                    }
                    try
                    {
                        currentI2C.Write(data);
                    }
                    catch(Exception e)
                    {
                        this.Log(LogLevel.Warning, "Device NACK: {0}", e.Message);
                        W(0x4C4, R(0x4C4) | 0x4); // DNACK
                        RaiseEvent(0x124);
                        return;
                    }
                    BytesTransferred += max;
                    W(0x54C, max);
                    if((R(0x550) & 7) == 1)
                    {
                        W(0x544, (uint)(ptr + max));
                    }
                    RaiseEvent(0x160); // LASTTX
                });
                break;
            }
            case 0x0: // STARTRX
            {
                RaiseEvent(0x14C); // RXSTARTED
                var max = R(0x538) & 0xFFFF;
                var ptr = (ulong)R(0x534);
                var t = token;
                if(LinkedTwis() != null)
                {
                    TwisRead((int)max, ptr, t);
                    break;
                }
                machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * (TwiByteMicroseconds() * (max + 1)), _ =>
                {
                    if(t != token)
                    {
                        return;
                    }
                    if(!AcquireDevice())
                    {
                        W(0x53C, 0);
                        RaiseEvent(0x124);
                        return;
                    }
                    var data = currentI2C.Read((int)max) ?? new byte[0];
                    var n = Math.Min((int)max, data.Length);
                    if(n > 0)
                    {
                        sysbus.WriteBytes(data, ptr, 0, n);
                    }
                    BytesTransferred += (ulong)n;
                    W(0x53C, (uint)n);
                    if((R(0x540) & 7) == 1)
                    {
                        W(0x534, (uint)(ptr + max));
                    }
                    RaiseEvent(0x15C); // LASTRX
                });
                break;
            }
            case 0x14: // STOP
            {
                var t = token;
                machine.ScheduleAction(TimeInterval.FromMicroseconds(5), _ =>
                {
                    if(t != token)
                    {
                        return;
                    }
                    currentI2C?.FinishTransmission();
                    currentI2C = null;
                    var target = LinkedTwis();
                    if(target != null && targetActive)
                    {
                        targetActive = false;
                        target.TwisStop();
                    }
                    twimSuspended = false;
                    RaiseEvent(0x104); // STOPPED
                });
                break;
            }
            case 0x1C: // SUSPEND
                twimSuspended = true;
                RaiseEvent(0x148);
                break;
            case 0x20: // RESUME
                break;
            }
        }

        private void TwiTask(long offset)
        {
            switch(offset)
            {
            case 0x8: // STARTTX
                twiState = TwiState.Transmitting;
                twiSuspended = false;
                txBuffer.Clear();
                if(!AcquireDevice())
                {
                    RaiseEvent(0x124);
                }
                break;
            case 0x0: // STARTRX
                rxQueue.Clear();
                if(twiState == TwiState.Transmitting && currentI2C != null && txBuffer.Count > 0)
                {
                    currentI2C.Write(txBuffer.ToArray());
                    txBuffer.Clear();
                }
                twiState = TwiState.Receiving;
                twiSuspended = false;
                if(!AcquireDevice())
                {
                    RaiseEvent(0x124);
                    return;
                }
                ScheduleTwiByte();
                break;
            case 0x14: // STOP
                if(twiState == TwiState.Transmitting && currentI2C != null && txBuffer.Count > 0)
                {
                    currentI2C.Write(txBuffer.ToArray());
                }
                txBuffer.Clear();
                rxQueue.Clear();
                currentI2C?.FinishTransmission();
                currentI2C = null;
                twiState = TwiState.Idle;
                RaiseEvent(0x104);
                break;
            case 0x1C: // SUSPEND
                // the bytes sent so far are on the wire: hand them over now, as a driver may disable and re-enable the
                // TWI before the repeated start (mbed does) and STARTRX would then find nothing buffered
                if(twiState == TwiState.Transmitting && currentI2C != null && txBuffer.Count > 0)
                {
                    currentI2C.Write(txBuffer.ToArray());
                    txBuffer.Clear();
                }
                twiSuspended = true;
                RaiseEvent(0x148);
                break;
            case 0x20: // RESUME
                twiSuspended = false;
                if(twiState == TwiState.Receiving)
                {
                    ScheduleTwiByte();
                }
                break;
            }
        }

        private void ScheduleTwiByte()
        {
            var t = token;
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * TwiByteMicroseconds(), _ =>
            {
                if(t != token || twiState != TwiState.Receiving || currentI2C == null)
                {
                    return;
                }
                // a device may answer more than the one byte asked for (a whole measurement): keep the rest
                if(rxQueue.Count == 0)
                {
                    var data = currentI2C.Read(1);
                    if(data != null)
                    {
                        foreach(var b in data)
                        {
                            rxQueue.Enqueue(b);
                        }
                    }
                }
                legacyRx = rxQueue.Count > 0 ? rxQueue.Dequeue() : (byte)0xFF;
                BytesTransferred++;
                RaiseEvent(0x138); // BB
                if(Short(0)) // BB_SUSPEND
                {
                    twiSuspended = true;
                    RaiseEvent(0x148);
                }
                if(Short(1)) // BB_STOP
                {
                    TwiTask(0x14);
                }
                RaiseEvent(0x108); // RXDREADY
            });
        }

        private void LegacyTwiTx(byte value)
        {
            txBuffer.Add(value);
            BytesTransferred++;
            var t = token;
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * TwiByteMicroseconds(), _ =>
            {
                if(t != token)
                {
                    return;
                }
                RaiseEvent(0x138); // BB
                if(Short(0))
                {
                    twiSuspended = true;
                    RaiseEvent(0x148);
                }
                if(Short(1))
                {
                    TwiTask(0x14);
                }
                RaiseEvent(0x11C); // TXDSENT
            });
        }

        private NRF52840_Serial LinkedTwis()
        {
            if(linkedTarget == null || linkedTarget.TwisMatch((int)(R(0x588) & 0x7F)) < 0)
            {
                return null;
            }
            return linkedTarget;
        }

        /// <summary>Master write to the linked TWIS: WRITE on the target, wait (clock stretching) until it has
        /// prepared a receive buffer and is not suspended, then move the data.</summary>
        private void TwisWrite(byte[] data, ulong ptr, int t, bool continuing)
        {
            var target = LinkedTwis();
            targetActive = true;
            if(!continuing)
            {
                target.TwisAddressed(true, (int)(R(0x588) & 0x7F));
            }
            WaitFor(() => continuing || target.TwisReady(true), t, () =>
            {
                var accepted = target.TwisReceive(data, continuing);
                BytesTransferred += (ulong)accepted;
                W(0x54C, (uint)accepted);
                if(accepted < data.Length)
                {
                    W(0x4C4, R(0x4C4) | 0x4); // DNACK: the target's buffer was full
                    RaiseEvent(0x124);
                    return;
                }
                if((R(0x550) & 7) == 1)
                {
                    W(0x544, (uint)(ptr + (ulong)data.Length));
                }
                RaiseEvent(0x160); // LASTTX
            }, TwiByteMicroseconds() * (data.Length + 1));
        }

        private void TwisRead(int max, ulong ptr, int t)
        {
            var target = LinkedTwis();
            targetActive = true;
            target.TwisAddressed(false, (int)(R(0x588) & 0x7F));
            WaitFor(() => target.TwisReady(false), t, () =>
            {
                var data = target.TwisTransmit(max);
                if(max > 0)
                {
                    sysbus.WriteBytes(data, ptr, 0, max);
                }
                BytesTransferred += (ulong)max;
                W(0x53C, (uint)max);
                if((R(0x540) & 7) == 1)
                {
                    W(0x534, (uint)(ptr + (ulong)max));
                }
                RaiseEvent(0x15C); // LASTRX
            }, TwiByteMicroseconds() * (max + 1));
        }

        private void WaitFor(Func<bool> condition, int t, Action then, double transferMicroseconds)
        {
            machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * TwiByteMicroseconds(), _ =>
            {
                if(t != token)
                {
                    return;
                }
                if(!condition())
                {
                    WaitFor(condition, t, then, transferMicroseconds);
                    return;
                }
                machine.ScheduleAction(TimeInterval.FromMicroseconds(1) * transferMicroseconds, __ =>
                {
                    if(t == token)
                    {
                        then();
                    }
                });
            });
        }

        internal void TwisAddressed(bool write, int address)
        {
            W(0x4D4, (uint)Math.Max(0, TwisMatch(address))); // MATCH
            RaiseEvent(write ? 0x164 : 0x168); // WRITE / READ
            if(Short(write ? 13 : 14)) // WRITE_SUSPEND / READ_SUSPEND
            {
                twisSuspended = true;
            }
        }

        internal bool TwisReady(bool write) => !twisSuspended && (write ? twisRxPrepared : twisTxPrepared);

        internal int TwisReceive(byte[] data, bool append = false)
        {
            var max = (int)(R(0x538) & 0xFFFF);
            var already = append ? (int)R(0x53C) : 0;
            var n = Math.Max(0, Math.Min(max - already, data.Length));
            if(!append)
            {
                RaiseEvent(0x14C); // RXSTARTED
            }
            if(n > 0)
            {
                sysbus.WriteBytes(data, R(0x534) + (ulong)already, 0, n);
            }
            W(0x53C, (uint)(already + n));
            if(already + data.Length > max)
            {
                W(0x4D0, R(0x4D0) | 0x1); // ERRORSRC.OVERFLOW
                RaiseEvent(0x124);
            }
            twisRxPrepared = false;
            return n;
        }

        internal byte[] TwisTransmit(int count)
        {
            var max = (int)(R(0x548) & 0xFFFF);
            RaiseEvent(0x150); // TXSTARTED
            var data = new byte[count];
            var n = Math.Min(max, count);
            if(n > 0)
            {
                sysbus.ReadBytes(R(0x544), n, data, 0);
            }
            for(var i = n; i < count; i++)
            {
                data[i] = (byte)R(0x5C0); // ORC
            }
            if(count > max)
            {
                W(0x4D0, R(0x4D0) | 0x8); // ERRORSRC.OVERREAD
                RaiseEvent(0x124);
            }
            W(0x54C, (uint)n);
            twisTxPrepared = false;
            return data;
        }

        internal void TwisStop()
        {
            twisRxPrepared = twisTxPrepared = false;
            RaiseEvent(0x104); // STOPPED
        }

        private NRF52840_Serial linkedTarget;
        private bool targetActive;
        private bool twimSuspended;
        private bool twisRxPrepared;
        private bool twisTxPrepared;
        private bool twisSuspended;
        private int token;
        private TwiState twiState;
        private bool twiSuspended;
        private bool csHigh = true;
        private II2CPeripheral currentI2C;
        private byte legacyRx;
        private uint semaphore;

        private readonly List<byte> txBuffer = new List<byte>();
        private readonly Queue<byte> rxQueue = new Queue<byte>();
        private readonly NullRegistrationPointContainerHelper<ISPIPeripheral> spi;
        private readonly SimpleContainerHelper<II2CPeripheral> i2c;

        private enum Mode
        {
            Disabled = 0,
            Spi = 1,
            Spis = 2,
            Twi = 5,
            Twim = 6,
            Spim = 7,
            Twis = 9
        }

        private enum TwiState
        {
            Idle,
            Transmitting,
            Receiving
        }
    }
}
