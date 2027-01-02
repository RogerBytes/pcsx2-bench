// SPDX-FileCopyrightText: 2026 RogerBytes
// SPDX-License-Identifier: GPL-3.0+

// The BozoEngine bench's additions to PCSX2 (tools/bench of BozoEngine: a port compared with PCSX2 on the same
// recordings). All of their code is in this folder; PCSX2's own files only call it, each call one line written
// BOZO_BENCH(...), so a new PCSX2 release takes them again with few conflicts (grep BOZO_BENCH to see them all).
//
// What the bench reads from PCSX2:
//  - PINE commands 0x20-0x3C (BenchPine.cpp): frame-exact control (lockstep, run-until), RAM/IOP/SPU dumps, save
//    states to files, pad presses, watches, an instruction trace, the event log, input recordings;
//  - the event log (BenchEvents.cpp): disc reads and seeks, DMA in and out of EE RAM, kernel calls, interrupts, pad
//    commands, SPU2 voices, one line per vsync; off (nothing written, nothing counted) until PINE 0x35 opens it;
//  - the environment variables BENCH_TRACE, BENCH_CYCLE_LOG, BENCH_CYCLE_WORDS, BENCH_KERNEL_TIMES,
//    BENCH_SOUND_FILE, BENCH_OSD_SCREEN, PCSX2_BENCH_IOP_PC, PCSX2_BENCH_IOP_TRACE (read once, at start).

#pragma once

#include "common/Pcsx2Defs.h"

#include <cstdio>

// One hook: a call into the bench's code (namespace BozoBench).
#define BOZO_BENCH(call) ::BozoBench::call
// Whether the bench's event log is open (a hook whose arguments cost something is guarded by it).
#define BOZO_BENCH_EVENTS (::BozoBench::g_event_log != nullptr)

class PadDualshock2;

namespace BozoBench
{
	extern std::FILE* g_event_log;

	// Interrupt causes raised in the field (printed and cleared at each vsync).
	extern u32 g_intc_raised[32], g_dmac_raised[32], g_iop_raised[32];
	inline void IntcRaised(int n) { g_intc_raised[n & 31]++; }
	inline void DmacRaised(int n) { g_dmac_raised[n & 31]++; }
	inline void IopIrqRaised(uint n) { g_iop_raised[n & 31]++; }

	// Disc drive (CDVD.cpp, Ps1CD.cpp).
	void CdvdSectorReady();
	void CdvdWaitDma();
	void CdvdSectorHanded();
	void CdvdReadDone();
	u32 CdvdSeekServed(u32 newsector, u32 delta, u32 cycles);
	void CdvdSeek(u32 newsector, u32 delta, bool seeking);
	void CdvdSeekTime(u32 seektime);
	void CdvdRead();
	void CdvdClock();
	void CdvdDmaStart(u32 blocks);

	// EE and IOP (COP0.cpp, R5900.cpp, R5900OpcodeImpl.cpp, R3000A.cpp).
	void Eret();
	void KernelInterrupt();
	void EventTest();
	void IntcCheck(uint mask, bool enabled);
	void Syscall(u32 call);
	void IopEventTest();
	bool IopTraceOn();
	void IopBlock(u32 pc);

	// Vsync (Counters.cpp, VMManager.cpp).
	void VSyncStart();
	void VSyncHoldAsk();   // the vsync's start: a hold asked for the end of this event test
	void VSyncHoldAsked(); // the end of the event test (R5900.cpp): the hold asked made there
	void VSyncHold();

	// State loads (Counters.cpp, IopCounters.cpp, SaveState.cpp).
	void RcntLoadKeep();
	void PsxRcntLoadKeep();
	void LoadRestore();
	// (02/01/2027, B162) a state loaded while a recording is replayed: PCSX2 cuts the recording at the loaded frame (a
	// re-record), so the run goes on with no recorded input (the first press after the state never made). True: the
	// recording kept whole, the replay going on from the loaded frame (BENCH_REPLAY_CUT=1: PCSX2's own behaviour)
	bool ReplayKeptOnLoad(bool replaying);
	void VSyncOnCPUThread();

	// Pad (PadDualshock2.cpp).
	void PadCommand(const PadDualshock2* pad, u8 slot, u8 command, u8 mode, bool poll);

	// SPU2 (SPU2/Dma.cpp, SPU2/spu2.cpp, SPU2/spu2sys.cpp).
	void AutoDma(int core, int bytes);
	void SoundSample(s32 left, s32 right);
	void KeyOn(int core, int voice);
	void KeyOff(int core, int voice);

	// DMA (Sif0.cpp, Sif1.cpp, SPR.cpp, Gif.cpp, Vif1_Dma.cpp).
	void DmaWrite(u32 madr, u32 bytes, const char* channel);
	void DmaWriteFromSpr(u32 madr, u32 bytes, u32 sadr);
	void DmaRead(u32 madr, u32 bytes, const char* channel, const u32* data);
	void DmaDigest(const char* channel, bool chain, u32 madr, u32 qwc, u32 tadr, bool gif);

	// BIOS (ps2/BiosTools.cpp): the console's screen type from BENCH_OSD_SCREEN.
	u8 OsdScreen(u8 config);

	// EE recompiler (x86/ix86-32/iR5900.cpp, x86/iR3000A.cpp).
	bool RecMemcheckLog(size_t i, u32 op, u32 bits, bool store);
	bool MemchecksCutBlocks();
	bool RecSkipMemcheck(u32 pc);
	void RecTrace(u32 pc);
	void RecIopBlock(u32 pc);

	// PINE (PINE.cpp): the bench's commands, 0x20 and up. False for an unknown command or a failed one.
	bool PineCommand(u8 command, u8* buf, u32& buf_cnt, u8* ret, u32& ret_cnt, u32 buf_size, u32 ret_size);
} // namespace BozoBench
