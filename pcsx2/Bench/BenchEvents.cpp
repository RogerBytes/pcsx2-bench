// SPDX-FileCopyrightText: 2026 RogerBytes
// SPDX-License-Identifier: GPL-3.0+

// The bench's event log and its per-vsync lines: what PCSX2 did, by frame, beside the port's own log. Every line here
// was written inline in PCSX2's files before (the bench's fork up to 01/01/2027); moved here unchanged, same text.

#include "Bench/Bench.h"
#include "Bench/BenchWatch.h"

#include "Common.h"
#include "CDVD/CDVD.h"
#include "Counters.h"
#include "DebugTools/DebugInterface.h"
#include "R3000A.h"
#include "R5900.h"
#include "SIO/Pad/PadDualshock2.h"
#include "SPU2/defs.h"
#include "VMManager.h"
#include "ps2/HwInternal.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <utility>
#include <vector>

namespace BozoBench
{
	std::FILE* g_event_log = nullptr;
	u32 g_intc_raised[32], g_dmac_raised[32], g_iop_raised[32];

	static bool EnvSet(const char* name)
	{
		const char* e = std::getenv(name);
		return e && *e;
	}

	// ---- Disc drive -------------------------------------------------------------------------------------------------

	void CdvdSectorReady()
	{
		if (g_event_log) // (31/12) each sector the drive reads ahead: its IOP cycle and the read-ahead then
			std::fprintf(g_event_log, "cdready iop %u buffered %u\n", psxRegs.cycle, cdvd.nextSectorsBuffered);
	}

	void CdvdWaitDma()
	{
		if (g_event_log) // (31/12) a sector ready but the IOP's DMA not armed: the drive waits for it
			std::fprintf(g_event_log, "cdwaitdma lsn %u iop %u buffered %u\n", cdvd.SeekToSector, psxRegs.cycle, cdvd.nextSectorsBuffered);
	}

	void CdvdSectorHanded()
	{
		if (g_event_log) // (25/12) each sector handed over: its IOP cycle and what was left buffered
			std::fprintf(g_event_log, "cdsector lsn %u iop %u buffered %u\n", cdvd.SeekToSector, psxRegs.cycle, cdvd.nextSectorsBuffered);
	}

	void CdvdReadDone()
	{
		if (g_event_log) // (24/12) the read's end, its frame beside its start's
			std::fprintf(g_event_log, "frame %u cdreaddone lsn %u iop %u\n", g_FrameCount, cdvd.SeekToSector, psxRegs.cycle);
	}

	u32 CdvdSeekServed(u32 newsector, u32 delta, u32 cycles)
	{
		// (29/12) the read served from the read-ahead: its figures too (the bench pairs each read's seek)
		if (g_event_log)
			std::fprintf(g_event_log, "frame %u cdseek lsn %u from %u delta %u seeking %d spinning %d buffered %u readtime %u rot %u speed %u spindl %u action %d iop %u served\n",
				g_FrameCount, newsector, cdvd.CurrentSector, delta, 0, cdvd.Spinning ? 1 : 0, cdvd.nextSectorsBuffered,
				cdvd.ReadTime, cdvd.RotSpeed, (uint)cdvd.Speed, (uint)cdvd.SpindlCtrl, (int)cdvd.Action, psxRegs.cycle);
		return cycles;
	}

	void CdvdSeek(u32 newsector, u32 delta, bool seeking)
	{
		// (25/12) each seek's figures, for the port's drive model
		if (g_event_log)
			std::fprintf(g_event_log, "frame %u cdseek lsn %u from %u delta %u seeking %d spinning %d buffered %u readtime %u rot %u speed %u spindl %u action %d iop %u\n",
				g_FrameCount, newsector, cdvd.CurrentSector, delta, seeking ? 1 : 0, cdvd.Spinning ? 1 : 0, cdvd.nextSectorsBuffered,
				cdvd.ReadTime, cdvd.RotSpeed, (uint)cdvd.Speed, (uint)cdvd.SpindlCtrl, (int)cdvd.Action, psxRegs.cycle);
	}

	void CdvdSeekTime(u32 seektime)
	{
		if (g_event_log)
			std::fprintf(g_event_log, "frame %u cdseektime %u iop %u\n", g_FrameCount, seektime, psxRegs.cycle);
	}

	void CdvdRead()
	{
		if (g_event_log) // the disc's reads, by frame
			std::fprintf(g_event_log, "frame %u cdread lsn %u sectors %u iop %u ee %u\n", g_FrameCount, cdvd.SeekToSector, cdvd.SectorCnt, psxRegs.cycle, cpuRegs.cycle);
	}

	void CdvdClock()
	{
		if (g_event_log) // (20/12, E13) the console's clock as the game reads it
			std::fprintf(g_event_log, "frame %u clock %02u-%02u-%02u %02u:%02u:%02u\n", static_cast<u32>(g_FrameCount),
				cdvd.RTC.year, cdvd.RTC.month, cdvd.RTC.day, cdvd.RTC.hour, cdvd.RTC.minute, cdvd.RTC.second);
	}

	void CdvdDmaStart(u32 blocks)
	{
		if (g_event_log) // (31/12) the IOP arms the drive's DMA: its cycle, and whether the drive waited
			std::fprintf(g_event_log, "cddmastart iop %u waiting %d blocks %u\n", psxRegs.cycle, cdvd.WaitingDMA ? 1 : 0, blocks);
	}

	// ---- EE and IOP -------------------------------------------------------------------------------------------------

	// BENCH_KERNEL_TIMES: each kernel call's and interrupt's entry, and each ERET: the time the console's kernel spends
	static const bool s_kernel_times = EnvSet("BENCH_KERNEL_TIMES");

	void Eret()
	{
		if (g_event_log && s_kernel_times)
			std::fprintf(g_event_log, "frame %u eret to 0x%x ee %u\n", static_cast<u32>(g_FrameCount),
				cpuRegs.CP0.n.Status.b.ERL ? cpuRegs.CP0.n.ErrorEPC : cpuRegs.CP0.n.EPC, cpuRegs.cycle);
	}

	void KernelInterrupt()
	{
		if (g_event_log && s_kernel_times)
			std::fprintf(g_event_log, "frame %u kint pc 0x%x stat 0x%x ee %u\n", static_cast<u32>(g_FrameCount), cpuRegs.pc,
				psHu32(INTC_STAT), cpuRegs.cycle);
	}

	// (24/12, BENCH_CYCLE_LOG=<file>) the EE's cycles between two event tests, idle in the kernel's idle loop
	// (0x81fc0), busy otherwise, and by pc (256 bytes): written at each vsync beside the port's (PS2X_CYCLE_LOG)
	static u64 s_cyc_busy = 0, s_cyc_idle = 0;
	static u32 s_cyc_last = 0;
	static std::unordered_map<u32, u64> s_cyc_pc;
	static const bool s_cyc_on = EnvSet("BENCH_CYCLE_LOG");

	void EventTest()
	{
		if (!s_cyc_on)
			return;
		const u32 d = cpuRegs.cycle - s_cyc_last;
		s_cyc_last = cpuRegs.cycle;
		if ((cpuRegs.pc & 0x1fffffff) >= 0x81fc0 && (cpuRegs.pc & 0x1fffffff) < 0x81fd0)
			s_cyc_idle += d;
		else
			s_cyc_busy += d;
		s_cyc_pc[cpuRegs.pc & 0x1fffff00u] += d;
	}

	void IntcCheck(uint mask, bool enabled)
	{
		// (29/12, A758) an INTC interrupt held back by the COP0 Status (DI, EXL, ERL), where and since when, and where
		// it is at last taken
		static bool s_held = false;
		if (g_event_log && (mask & 0x400))
		{
			if (!enabled && !s_held)
				std::fprintf(g_event_log, "frame %u intc held pc 0x%x status 0x%x intc_stat 0x%x ee %u\n",
					static_cast<u32>(g_FrameCount), cpuRegs.pc, cpuRegs.CP0.n.Status.val, psHu32(INTC_STAT), cpuRegs.cycle);
			if (enabled)
				std::fprintf(g_event_log, "frame %u intc taken pc 0x%x status 0x%x intc_stat 0x%x%s ee %u\n",
					static_cast<u32>(g_FrameCount), cpuRegs.pc, cpuRegs.CP0.n.Status.val, psHu32(INTC_STAT),
					s_held ? " (was held)" : "", cpuRegs.cycle);
			s_held = !enabled;
		}
	}

	void Syscall(u32 call)
	{
		if (!g_event_log)
			return;
		if (s_kernel_times)
			std::fprintf(g_event_log, "frame %u ksys 0x%x ra 0x%x ee %u\n", static_cast<u32>(g_FrameCount), call,
				cpuRegs.GPR.n.ra.UL[0], cpuRegs.cycle);
		// (25/12) the thread and semaphore calls (0x20-0x4f), with the caller and the first arguments
		if (call >= 0x20 && call <= 0x4f && call != 0x2f)
			std::fprintf(g_event_log, "frame %u syscall 0x%x ra 0x%x a0 0x%x a1 0x%x ee %u\n", static_cast<u32>(g_FrameCount), call,
				cpuRegs.GPR.n.ra.UL[0], cpuRegs.GPR.n.a0.UL[0], cpuRegs.GPR.n.a1.UL[0], cpuRegs.cycle);
		// (29/12, A748-A750) the interrupt handlers' calls (0x10-0x17, 0x1a, 0x1b) with INTC_STAT and INTC_MASK then
		if ((call >= 0x10 && call <= 0x17) || call == 0x1a || call == 0x1b)
			std::fprintf(g_event_log, "frame %u syscall 0x%x ra 0x%x a0 0x%x a1 0x%x intc_stat 0x%x intc_mask 0x%x ee %u\n",
				static_cast<u32>(g_FrameCount), call, cpuRegs.GPR.n.ra.UL[0], cpuRegs.GPR.n.a0.UL[0], cpuRegs.GPR.n.a1.UL[0],
				psHu32(INTC_STAT), psHu32(INTC_MASK), cpuRegs.cycle);
	}

	static std::pair<u32, u32> FrameSpan(const char* name)
	{
		const char* e = std::getenv(name);
		if (!e || !*e)
			return {1, 0};
		char* end = nullptr;
		const u32 a = static_cast<u32>(std::strtoul(e, &end, 10));
		return {a, *end == '-' ? static_cast<u32>(std::strtoul(end + 1, nullptr, 10)) : a};
	}

	void IopEventTest()
	{
		// (28/12, PCSX2_BENCH_IOP_PC=<first>-<last> vsyncs) the IOP's pc at its event tests, at most every 512 cycles:
		// what the IOP is doing after each vblank; (29/12) its modules once, their code's place
		static const std::pair<u32, u32> span = FrameSpan("PCSX2_BENCH_IOP_PC");
		static u32 last = 0;
		static bool modulesLogged = false;
		if (!g_event_log || g_FrameCount < span.first || g_FrameCount > span.second)
			return;
		if (!modulesLogged)
		{
			modulesLogged = true;
			for (const IopMod& m : r3000Debug.GetModuleList())
				std::fprintf(g_event_log, "frame %u iop module %s text 0x%x size 0x%x\n", static_cast<u32>(g_FrameCount),
					m.name.c_str(), m.text_addr, m.text_size);
		}
		if (psxRegs.cycle - last >= 512)
		{
			last = psxRegs.cycle;
			std::fprintf(g_event_log, "frame %u iop pc 0x%x ra 0x%x sp 0x%x iop %u\n", static_cast<u32>(g_FrameCount),
				psxRegs.pc, psxRegs.GPR.n.ra, psxRegs.GPR.n.sp, psxRegs.cycle);
		}
	}

	// (29/12, PCSX2_BENCH_IOP_TRACE=<first>-<last> vsyncs) every IOP block entered, with its return address and the IOP
	// cycle: the time each module's function takes
	bool IopTraceOn()
	{
		static const bool on = std::getenv("PCSX2_BENCH_IOP_TRACE") != nullptr;
		return on;
	}

	void IopBlock(u32 pc)
	{
		static const std::pair<u32, u32> span = [] {
			std::pair<u32, u32> s{1, 0};
			if (const char* e = std::getenv("PCSX2_BENCH_IOP_TRACE"))
				std::sscanf(e, "%u-%u", &s.first, &s.second);
			return s;
		}();
		if (g_event_log && g_FrameCount >= span.first && g_FrameCount <= span.second)
			std::fprintf(g_event_log, "frame %u iopblk 0x%x ra 0x%x iop %u\n", static_cast<u32>(g_FrameCount), pc,
				psxRegs.GPR.n.ra, psxRegs.cycle);
	}

	// ---- Vsync ------------------------------------------------------------------------------------------------------

	static u64 s_sound_samples = 0; // the 48 kHz samples mixed so far

	void VSyncStart()
	{
		// (02/01/2027, B102: a window's trace cut at 118 784 bytes, PCSX2 stopped by the bench with its last megabyte
		// of lines still buffered) the trace written out at each vsync: a stopped run keeps every vsync it traced
		if (g_trace_log)
			std::fflush(g_trace_log);
		if (g_watch_log)
			std::fflush(g_watch_log);
		if (g_event_log) // (25/12) each vsync's IOP cycle: where the game's polls of a disc read's end fall
			std::fprintf(g_event_log, "frame %u vsync iop %u ee %u snd %llu\n", static_cast<u32>(g_FrameCount), psxRegs.cycle, cpuRegs.cycle,
				static_cast<unsigned long long>(s_sound_samples));
		// (31/12) the field's INTC, DMAC and IOP causes raised, beside the port's "[bench] act" lines
		if (g_event_log)
		{
			std::fprintf(g_event_log, "frame %u act intc", static_cast<u32>(g_FrameCount));
			for (int k = 0; k < 32; k++)
				if (g_intc_raised[k])
					std::fprintf(g_event_log, " %d:%u", k, g_intc_raised[k]);
			std::fprintf(g_event_log, " dmac");
			for (int k = 0; k < 32; k++)
				if (g_dmac_raised[k])
					std::fprintf(g_event_log, " %d:%u", k, g_dmac_raised[k]);
			std::fprintf(g_event_log, " iop");
			for (int k = 0; k < 32; k++)
				if (g_iop_raised[k])
					std::fprintf(g_event_log, " %d:%u", k, g_iop_raised[k]);
			std::fprintf(g_event_log, "\n");
		}
		std::memset(g_iop_raised, 0, sizeof(g_iop_raised));
		std::memset(g_intc_raised, 0, sizeof(g_intc_raised));
		std::memset(g_dmac_raised, 0, sizeof(g_dmac_raised));

		// (24/12) the EE's busy and idle cycles since the last vsync, one line a vsync; (A252) the timers T0 and T3 and
		// the words of BENCH_CYCLE_WORDS (hexadecimal, comma-separated); the vsync's 8 heaviest places
		static std::FILE* log = [] {
			const char* path = std::getenv("BENCH_CYCLE_LOG");
			return path && *path ? std::fopen(path, "w") : nullptr;
		}();
		if (log)
		{
			std::fprintf(log, "vsync %u busy %llu idle %llu", static_cast<u32>(g_FrameCount),
				static_cast<unsigned long long>(s_cyc_busy), static_cast<unsigned long long>(s_cyc_idle));
			std::fprintf(log, " t0 %u t3 %u", rcntRcount(0), rcntRcount(3));
			static const std::vector<u32> words = [] {
				std::vector<u32> out;
				if (const char* e = std::getenv("BENCH_CYCLE_WORDS"))
					for (const char* p = e; *p;)
					{
						char* end = nullptr;
						const unsigned long v = std::strtoul(p, &end, 16);
						if (end == p)
							break;
						out.push_back(static_cast<u32>(v));
						p = (*end == ',') ? end + 1 : end;
					}
				return out;
			}();
			for (u32 w : words)
				std::fprintf(log, " %x=%x", w, memRead32(w));
			std::fprintf(log, "\n");
			std::vector<std::pair<u64, u32>> top;
			top.reserve(s_cyc_pc.size());
			for (const auto& [pc, c] : s_cyc_pc)
				top.emplace_back(c, pc);
			std::sort(top.begin(), top.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
			for (size_t i = 0; i < top.size() && i < 8; ++i)
				std::fprintf(log, "  pc %06x %llu\n", top[i].second, static_cast<unsigned long long>(top[i].first));
			std::fflush(log);
		}
		s_cyc_busy = s_cyc_idle = 0;
		s_cyc_pc.clear();
	}

	// ---- Pad --------------------------------------------------------------------------------------------------------

	void PadCommand(const PadDualshock2* pad, u8 slot, u8 command, u8 mode, bool poll)
	{
		// (25/12) each command the IOP's pad driver sends, with the mode answered and the IOP cycle; (30/12) a poll's
		// buttons and sticks: the inputs the game really read at this frame
		if (!g_event_log)
			return;
		std::fprintf(g_event_log, "frame %u padcmd slot %u cmd 0x%02x mode 0x%02x iop %u",
			static_cast<u32>(g_FrameCount), slot, command, mode, psxRegs.cycle);
		if (poll)
			std::fprintf(g_event_log, " buttons %04x sticks %02x %02x %02x %02x", pad->GetButtons() & 0xffff,
				pad->GetPressure(PadDualshock2::Inputs::PAD_R_RIGHT), pad->GetPressure(PadDualshock2::Inputs::PAD_R_UP),
				pad->GetPressure(PadDualshock2::Inputs::PAD_L_RIGHT), pad->GetPressure(PadDualshock2::Inputs::PAD_L_UP));
		std::fprintf(g_event_log, "\n");
	}

	// ---- SPU2 -------------------------------------------------------------------------------------------------------

	void AutoDma(int core, int bytes)
	{
		if (g_event_log) // (28/12) the sound streamed by AutoDMA (a film's sound): each transfer, its size, the IOP's cycle
			std::fprintf(g_event_log, "frame %u adma core %d bytes %d iopcyc %u\n", static_cast<u32>(g_FrameCount), core, bytes,
				psxRegs.cycle);
	}

	void SoundSample(s32 left, s32 right)
	{
		// (30/12, BENCH_SOUND_FILE=<path>) the final mix, each 48 kHz sample as signed 16-bit left then right (before
		// the output's DC filter and volume); the count given on each vsync's event line (" snd N")
		static std::FILE* const sound = [] {
			const char* path = std::getenv("BENCH_SOUND_FILE");
			return path && *path ? std::fopen(path, "wb") : nullptr;
		}();
		if (sound)
		{
			const s16 pair[2] = {static_cast<s16>(left), static_cast<s16>(right)};
			std::fwrite(pair, sizeof(pair), 1, sound);
		}
		++s_sound_samples;
	}

	void KeyOn(int core, int voice)
	{
		if (g_event_log) // (20/12, E13) each voice started, set beside the engine's
			std::fprintf(g_event_log, "frame %u keyon core %d voice %d start 0x%x pitch 0x%x\n", static_cast<u32>(g_FrameCount),
				core, voice, Cores[core].Voices[voice].StartA * 2, Cores[core].Voices[voice].Pitch);
	}

	void KeyOff(int core, int voice)
	{
		if (g_event_log) // (28/12) the voices released too: a film's sound's end
			std::fprintf(g_event_log, "frame %u keyoff core %d voice %d iopcyc %u\n", static_cast<u32>(g_FrameCount), core, voice,
				psxRegs.cycle);
	}

	// ---- BIOS -------------------------------------------------------------------------------------------------------

	u8 OsdScreen(u8 config)
	{
		// (25/12, BENCH_OSD_SCREEN=0|1|2) the console's screen type (bits 1-2: 4:3, full, 16:9) set as the port's
		// console is, not as this BIOS's NVM keeps it
		if (const char* screen = std::getenv("BENCH_OSD_SCREEN"); screen && *screen >= '0' && *screen <= '2')
			return static_cast<u8>((config & ~0x6u) | ((*screen - '0') << 1));
		return config;
	}
} // namespace BozoBench
