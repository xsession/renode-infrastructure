//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;

using Antmicro.Renode.Core;

namespace Antmicro.Renode.Peripherals.Sensors
{
    /// <summary>
    /// A chip whose registers have different widths, high byte first, behind a pointer that stays where it is unless
    /// <see cref="Next"/> moves it. A register takes a written value when its last byte has come.
    /// </summary>
    public abstract class SizedRegisterChip : SensorChip
    {
        protected SizedRegisterChip(IMachine machine) : base(machine)
        {
        }

        public override void Reset()
        {
            Array.Clear(Registers, 0, Registers.Length);
            pointer = 0;
            FinishTransmission();
            base.Reset();
        }

        public override void Write(byte[] data)
        {
            Update();
            foreach(var value in data)
            {
                if(!addressed)
                {
                    addressed = true;
                    count = word = 0;
                    var address = Address(value);
                    pointer = address < 0 ? pointer : address;
                    continue;
                }
                word = word << 8 | value;
                if(++count < Bytes(pointer))
                {
                    continue;
                }
                var (at, all) = (pointer, word);
                count = word = 0;
                pointer = Next(at);
                WriteRegister(at, all);
            }
        }

        public override byte[] Read(int count = 1)
        {
            Update();
            if(addressed)
            {
                addressed = false;
                this.count = 0;
            }
            var answer = new byte[count];
            for(var i = 0; i < count; i++)
            {
                var bytes = Bytes(pointer);
                if(this.count == 0)
                {
                    word = ReadRegister(pointer);
                }
                answer[i] = (byte)(word >> 8 * (bytes - 1 - this.count));
                if(++this.count >= bytes)
                {
                    this.count = 0;
                    pointer = Next(pointer);
                }
            }
            return answer;
        }

        public override void FinishTransmission()
        {
            addressed = false;
            count = 0;
        }

        protected abstract int Bytes(int register);

        /// <summary>The register a first byte means, -1 when the chip does not accept it and keeps its pointer.</summary>
        protected virtual int Address(byte first) => first;
        protected virtual int Next(int register) => register;

        protected virtual int ReadRegister(int register) => Registers[register];

        protected virtual void WriteRegister(int register, int value)
        {
            Registers[register] = value;
        }

        protected readonly int[] Registers = new int[256];
        private int pointer, word, count;
        private bool addressed;
    }
}
