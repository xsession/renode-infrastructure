//
// Copyright (c) Antmicro, (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//

#include "arch_callbacks.h"
#include "renode_imports.h"

EXTERNAL_AS(void,    AcknowledgeInterrupt, tlib_acknowledge_interrupt, int32_t)
EXTERNAL_AS(void,    OnCpuHalted,          tlib_on_cpu_halted)
EXTERNAL_AS(void,    OnCpuPowerDown,       tlib_on_cpu_power_down)
EXTERNAL_AS(void,    AvrReti,              tlib_avr_reti)
EXTERNAL_AS(int32_t, AvrSleep,             tlib_avr_sleep)
EXTERNAL_AS(void,    AvrWake,              tlib_avr_wake)
EXTERNAL_AS(void,    AvrWdr,               tlib_avr_wdr)
EXTERNAL_AS(void,    AvrSpm,               tlib_avr_spm, uint32_t, uint32_t)
EXTERNAL_AS(void,    AvrUndefined,         tlib_avr_undefined, uint32_t, uint32_t)
