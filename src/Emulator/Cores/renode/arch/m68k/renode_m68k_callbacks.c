//
// Copyright (c) 2026 embeddyn contributors
// This file is licensed under the MIT License.
//

#include "arch_callbacks.h"
#include "renode_imports.h"

EXTERNAL_AS(void, OnCpuHalted,          tlib_on_cpu_halted)
EXTERNAL_AS(void, OnStopped,            tlib_cpu32_stopped, int32_t)
EXTERNAL_AS(int32_t, OnAcknowledge,     tlib_cpu32_acknowledge, int32_t)
EXTERNAL_AS(void, OnResetInstruction,   tlib_cpu32_reset_instruction)
EXTERNAL_AS(void, OnControlRegister,    tlib_cpu32_control_register, uint32_t, uint32_t)
