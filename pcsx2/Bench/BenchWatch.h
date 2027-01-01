// SPDX-FileCopyrightText: 2026 RogerBytes
// SPDX-License-Identifier: GPL-3.0+

// The bench's watches (log-only memchecks) and instruction trace: their state, shared by BenchPine.cpp (set by PINE),
// BenchRec.cpp (the recompiler's side) and BenchDma.cpp (the DMA side of the write watch).

#pragma once

#include "common/Pcsx2Defs.h"

#include <cstdio>

namespace BozoBench
{
	// A log-only memcheck's result flag (PCSX2's MEMCHECK_LOG, 0x01, which its later versions no longer name): never
	// MEMCHECK_BREAK's bit, so PCSX2 does not stop on it
	inline constexpr int kMemcheckLog = 0x01;

	// PINE 0x2C/0x2F: each watched access logged to this file, the VM not paused; only from pcs in [lo, hi) when hi != 0
	extern std::FILE* g_watch_log;
	extern u32 g_watch_pc_lo, g_watch_pc_hi;

	// PINE 0x33 or BENCH_TRACE: each instruction in [lo, hi) (or [lo2, hi2)) logged before it runs, frames [f0, f1]
	extern std::FILE* g_trace_log;
	extern u32 g_trace_lo, g_trace_hi, g_trace_f0, g_trace_f1, g_trace_lo2, g_trace_hi2;
} // namespace BozoBench
