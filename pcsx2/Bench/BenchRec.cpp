// SPDX-FileCopyrightText: 2026 RogerBytes
// SPDX-License-Identifier: GPL-3.0+

// The bench's side of the recompilers: its watches (log-only memchecks, emitted inside a block without cutting it),
// its instruction trace, and the IOP block trace. Moved here unchanged from iR5900.cpp and iR3000A.cpp.

#include "Bench/Bench.h"
#include "Bench/BenchWatch.h"

#include "Common.h"
#include "Counters.h"
#include "DebugTools/Breakpoints.h"
#include "R5900OpcodeTables.h"
#include "VUmicro.h"
#include "x86/iR5900.h"

#include "common/emitter/x86emitter.h"

#include <cstdlib>

using namespace x86Emitter;
using namespace R5900;

namespace BozoBench
{
	std::FILE* g_watch_log = nullptr;
	u32 g_watch_pc_lo = 0, g_watch_pc_hi = 0;

	std::FILE* g_trace_log = nullptr;
	u32 g_trace_lo = 0, g_trace_hi = 0, g_trace_f0 = 0, g_trace_f1 = 0xFFFFFFFFu;
	u32 g_trace_lo2 = 0, g_trace_hi2 = 0; // (30/12) a second range, from BENCH_TRACE only

	// the access a watch hit, as the recompiled code set it before calling MemcheckLog
	static u32 s_access_addr = 0, s_access_op = 0, s_access_bits = 0, s_access_store = 0;

	// (30/12, BENCH_TRACE=<lo>-<hi>[,<lo2>-<hi2>]@<f0>-<f1>:<path>, hexadecimal pcs, decimal frames) the instruction trace
	// set from the start, before any block is compiled: a reference run's trace without PINE
	static const bool s_trace_env = [] {
		const char* e = std::getenv("BENCH_TRACE");
		if (!e || !*e)
			return false;
		unsigned lo = 0, hi = 0, lo2 = 0, hi2 = 0, f0 = 0, f1 = 0;
		int used = 0;
		if (std::sscanf(e, "%x-%x,%x-%x@%u-%u:%n", &lo, &hi, &lo2, &hi2, &f0, &f1, &used) != 6 || used <= 0)
		{
			lo2 = hi2 = 0;
			used = 0;
			if (std::sscanf(e, "%x-%x@%u-%u:%n", &lo, &hi, &f0, &f1, &used) != 4 || used <= 0)
				return false;
		}
		g_trace_lo2 = lo2;
		g_trace_hi2 = hi2;
		g_trace_log = std::fopen(e + used, "w");
		if (!g_trace_log)
			return false;
		std::setvbuf(g_trace_log, nullptr, _IOFBF, 1 << 20);
		g_trace_lo = lo;
		g_trace_hi = hi;
		g_trace_f0 = f0;
		g_trace_f1 = f1;
		return true;
	}();

	// an instruction with a delay slot (a branch or jump, not a syscall or ERET)
	static bool HasDelaySlot(u32 at)
	{
		const OPCODE& opcode = GetInstruction(memRead32(at));
		if ((opcode.flags == (IS_BRANCH | BRANCHTYPE_SYSCALL)) || (opcode.flags == (IS_BRANCH | BRANCHTYPE_ERET)))
			return false;
		return (opcode.flags & IS_BRANCH) != 0;
	}

	static void TraceLine(u32 f, u32 at, bool delay_slot)
	{
		// before the instruction runs: its code, the integer registers it names (rs, rt), every float register and the
		// accumulator
		const u32 code = memRead32(at);
		const u32 rs = (code >> 21) & 0x1F, rt = (code >> 16) & 0x1F;
		std::fprintf(g_trace_log, "f %u pc %08x code %08x rs %08x%08x rt %08x%08x acc %08x fpr", f, at, code,
			cpuRegs.GPR.r[rs].UL[1], cpuRegs.GPR.r[rs].UL[0], cpuRegs.GPR.r[rt].UL[1], cpuRegs.GPR.r[rt].UL[0],
			fpuRegs.ACC.UL);
		for (int k = 0; k < 32; k++)
			std::fprintf(g_trace_log, " %08x", fpuRegs.fpr[k].UL);
		// (20/12, A1c) a VU0 macro instruction (COP2, LQC2, SQC2): its three vector registers, the accumulator, Q and
		// the integer registers it may name
		const u32 major = code >> 26;
		if (major == 0x12 || major == 0x36 || major == 0x3E)
		{
			const u32 ft = (code >> 16) & 0x1F, fs = (code >> 11) & 0x1F, fd = (code >> 6) & 0x1F;
			std::fprintf(g_trace_log, " vu0 vf%u %08x%08x%08x%08x vf%u %08x%08x%08x%08x vf%u %08x%08x%08x%08x"
				" acc %08x%08x%08x%08x q %08x vi%u %04x vi%u %04x",
				fd, VU0.VF[fd].UL[3], VU0.VF[fd].UL[2], VU0.VF[fd].UL[1], VU0.VF[fd].UL[0],
				fs, VU0.VF[fs].UL[3], VU0.VF[fs].UL[2], VU0.VF[fs].UL[1], VU0.VF[fs].UL[0],
				ft, VU0.VF[ft].UL[3], VU0.VF[ft].UL[2], VU0.VF[ft].UL[1], VU0.VF[ft].UL[0],
				VU0.ACC.UL[3], VU0.ACC.UL[2], VU0.ACC.UL[1], VU0.ACC.UL[0], VU0.VI[REG_Q].UL,
				fs & 0xF, VU0.VI[fs & 0xF].UL & 0xFFFF, ft & 0xF, VU0.VI[ft & 0xF].UL & 0xFFFF);
		}
		// (27/12) the EE's cycle count (its block's: the recompiler counts a block's cycles at its end)
		std::fprintf(g_trace_log, " cyc %llu", static_cast<unsigned long long>(cpuRegs.cycle));
		if (delay_slot)
			std::fputs(" ds", g_trace_log);
		std::fputc('\n', g_trace_log);
		if (s_trace_env) // a reference run may be ended without closing it
			std::fflush(g_trace_log);
	}

	static void TraceInsn(u32 at)
	{
		if (!g_trace_log)
			return;
		const u32 f = static_cast<u32>(g_FrameCount);
		if (f < g_trace_f0 || f > g_trace_f1)
			return;
		TraceLine(f, at, false);
		// (22/12) a branch's or jump's delay slot is compiled without a call of its own: its line logged here, with the
		// registers as they are before the branch (" ds" at its end)
		if (HasDelaySlot(at))
			TraceLine(f, at + 4, true);
	}

	static void MemcheckLog(size_t i)
	{
		if (!g_watch_log)
			return;
		if (g_watch_pc_hi && (cpuRegs.pc < g_watch_pc_lo || cpuRegs.pc >= g_watch_pc_hi))
			return;
		const auto checks = CBreakPoints::GetMemChecks(BREAKPOINT_EE);
		if (i >= checks.size())
			return;
		// the access's address, instruction and size as the recompiled code set them; registers flushed before the
		// call: a store's value its source register, a load's the memory it reads
		const u32 addr = s_access_addr;
		const u32 op = s_access_op;
		const u32 size = s_access_bits / 8;
		const bool store = s_access_store != 0;
		const GPR_reg& rt = cpuRegs.GPR.r[(op >> 16) & 0x1F];
		u32 v[4] = {0, 0, 0, 0};
		if (store && (op >> 26) == 0x39) // SWC1: the float register's value
		{
			v[0] = fpuRegs.fpr[(op >> 16) & 0x1F].UL;
		}
		else if (store && (op >> 26) == 0x3E) // SQC2: VU0's vector register's
		{
			for (int k = 0; k < 4; k++)
				v[k] = VU0.VF[(op >> 16) & 0x1F].UL[k];
		}
		else if (store)
		{
			for (int k = 0; k < 4; k++)
				v[k] = rt.UL[k];
		}
		else
		{
			for (u32 k = 0; k < 4 && k * 4 < (size < 4 ? 4 : size); k++)
				v[k] = memRead32((addr & ~3u) + k * 4);
		}
		// (23/12) the same load again with the same value by the same instruction in the same frame: counted, written
		// once as "frame F repeat N" when another access comes
		static u32 last_pc = 0, last_addr = 0, last_frame = ~0u, last_v0 = 0, repeats = 0;
		static bool last_store = false;
		const u32 frame_now = static_cast<u32>(g_FrameCount);
		if (!store && !last_store && cpuRegs.pc == last_pc && addr == last_addr && frame_now == last_frame && v[0] == last_v0)
		{
			repeats++;
			return;
		}
		if (repeats)
			std::fprintf(g_watch_log, "frame %u repeat %u of the load at 0x%08x\n", last_frame, repeats, last_pc);
		repeats = 0;
		last_pc = cpuRegs.pc;
		last_addr = addr;
		last_frame = frame_now;
		last_v0 = v[0];
		last_store = store;
		std::fprintf(g_watch_log, "frame %u %s 0x%08x ra 0x%08x watch 0x%08x addr 0x%08x size %u value 0x%08x %08x %08x %08x\n",
			frame_now, store ? "store" : "load", cpuRegs.pc, cpuRegs.GPR.n.ra.UL[0], checks[i].start,
			addr, size, v[0], v[1], v[2], v[3]);
	}

	bool RecMemcheckLog(size_t i, u32 op, u32 bits, bool store)
	{
		// called by recMemcheck for a check that hit (ecx = the access's address); emits the call for a log-only one
		const auto checks = CBreakPoints::GetMemChecks(BREAKPOINT_EE);
		if (!(checks[i].result & kMemcheckLog))
			return false;
		xMOV(ptr32[&s_access_addr], ecx);
		xMOV(ptr32[&s_access_op], op);
		xMOV(ptr32[&s_access_bits], bits);
		xMOV(ptr32[&s_access_store], store ? 1 : 0);
		xMOV(eax, i);
		xFastCall((void*)MemcheckLog, eax);
		// the call clobbers ecx/edx: the access range set again for the next checks
		_eeMoveGPRtoR(ecx, (op >> 21) & 0x1F, false);
		if (static_cast<s16>(op) != 0)
			xADD(ecx, static_cast<s16>(op));
		if (bits == 128)
			xAND(ecx, ~0x0F);
		xFastCall((void*)standardizeBreakpointAddress, ecx);
		xMOV(ecx, eax);
		xMOV(edx, eax);
		xADD(edx, bits / 8);
		return true;
	}

	bool MemchecksCutBlocks()
	{
		// (22/12) whether a memcheck needs its own block: only one that breaks (the debugger's); the bench's watches only
		// log, checked inside the block (cut blocks moved the EE's event tests: the game's timing not the same as
		// without the watch)
		for (const auto& mc : CBreakPoints::GetMemChecks(BREAKPOINT_EE))
			if (mc.result & MEMCHECK_BREAK)
				return true;
		return false;
	}

	bool RecSkipMemcheck(u32 pc)
	{
		// (22/12) the watches logged only from pcs in [lo, hi): the check not compiled at all elsewhere
		return g_watch_pc_hi && !MemchecksCutBlocks() && (pc < g_watch_pc_lo || pc >= g_watch_pc_hi);
	}

	void RecTrace(u32 pc)
	{
		// the instruction trace (its range set at compile time; the caches cleared when it changes)
		if ((g_trace_hi && pc >= g_trace_lo && pc < g_trace_hi) || (g_trace_hi2 && pc >= g_trace_lo2 && pc < g_trace_hi2))
		{
			iFlushCall(FLUSH_EVERYTHING);
			xFastCall((void*)TraceInsn, pc);
		}
	}

	void RecIopBlock(u32 pc)
	{
		// (29/12, PCSX2_BENCH_IOP_TRACE) every IOP block entered logged (its pc, $ra, the IOP cycle) in the window
		if (IopTraceOn())
			xFastCall((void*)IopBlock, pc);
	}
} // namespace BozoBench
