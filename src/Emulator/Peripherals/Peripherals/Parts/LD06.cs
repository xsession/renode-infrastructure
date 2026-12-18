//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//
using System;
using System.Collections.Generic;

using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Parts
{
    /// <summary>
    /// LDROBOT LD06: the LD19's protocol (LDROBOT's ldlidar_stl_ros driver is written for the LD06 and parses the same
    /// 47-byte packet) at 230400, 4500 measurements/s, 10 Hz. Same model; the class exists for the name.
    /// </summary>
    public class LD06 : LD19
    {
        public LD06(IMachine machine, IUART uart = null) : base(machine, uart)
        {
        }
    }
}
