//
// Copyright (c) Antmicro, (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//

#include "arch_callbacks.h"
#include "renode_imports.h"

EXTERNAL_AS(void,    OnCpuHalted,      tlib_on_cpu_halted)
EXTERNAL_AS(void,    OnCpuPowerDown,   tlib_on_cpu_power_down)
EXTERNAL_AS(void,    OnWake,           tlib_c2000_wake)
EXTERNAL_AS(int32_t, GetVector,        tlib_c2000_vector, int32_t)
EXTERNAL_AS(void,    OnEstop,          tlib_c2000_estop, int32_t)
EXTERNAL_AS(void,    OnIack,           tlib_c2000_iack, int32_t)
EXTERNAL_AS(void,    OnResetRequest,   tlib_c2000_reset_request)
