//
// Copyright (c) Antmicro, (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//

#include "arch_callbacks.h"
#include "renode_imports.h"

EXTERNAL_AS(void, OnCpuHalted,       tlib_on_cpu_halted)
EXTERNAL_AS(void, OnCpuPowerDown,    tlib_on_cpu_power_down)
EXTERNAL_AS(void, OnResetRequest,    tlib_dspic_reset_request, int32_t)
EXTERNAL_AS(void, OnClearWatchdog,   tlib_dspic_clrwdt)
EXTERNAL_AS(void, OnWake,            tlib_dspic_wake)
EXTERNAL_AS(void, OnTableWrite,      tlib_dspic_table_write, uint32_t, uint32_t, int32_t)
