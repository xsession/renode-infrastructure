// Copyright (c) 2026 embeddyn contributors; MIT License.
#include "arch_callbacks.h"
#include "renode_imports.h"

EXTERNAL_AS(void, AcknowledgeInterrupt, tlib_acknowledge_interrupt, int32_t)
EXTERNAL_AS(void, OnCpuPowerDown,       tlib_on_cpu_power_down)
EXTERNAL_AS(void, OnCoreEvent,          tlib_core_event, uint32_t)
EXTERNAL_AS(void, OnUndefined,          tlib_core_undefined, uint32_t, uint32_t)
