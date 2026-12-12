//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//

#include "arch_callbacks.h"
#include "renode_imports.h"

EXTERNAL_AS(void, OnCpuHalted,    tlib_on_cpu_halted)
EXTERNAL_AS(void, OnStandby,      tlib_dsp563_standby, int32_t)
EXTERNAL_AS(void, OnAcknowledge,  tlib_dsp563_acknowledge, int32_t)
