// SPDX-FileCopyrightText: 2026 RogerBytes
// SPDX-License-Identifier: GPL-3.0+

// The bench's DMA lines: transfers into EE RAM (SIF0, fromSPR) in the event log and against the write watches,
// transfers out of it (SIF1: the EE's requests to the IOP), and the GIF and VIF1 transfers' digests (DmaDigest.h).

#include "Bench/Bench.h"
#include "Bench/BenchWatch.h"
#include "Bench/DmaDigest.h"

#include "Common.h"
#include "Counters.h"
#include "DebugTools/Breakpoints.h"
#include "R3000A.h"

#include <algorithm>
#include <cstring>

namespace BozoBench
{
	static u32 s_dma_src = 0; // (21/12) a scratchpad copy's source (its offset, 0x80000000 set), 0 for other channels

	void DmaWrite(u32 madr, u32 bytes, const char* channel)
	{
		if (g_event_log && bytes) // every transfer into EE RAM, for the timelines
		{
			std::fprintf(g_event_log, "frame %u dma %s addr 0x%08x size %u cyc %llu", static_cast<u32>(g_FrameCount), channel,
				madr & 0x1FFFFFFu, bytes, static_cast<unsigned long long>(cpuRegs.cycle)); // (27/12) EE cycle: the replies' times
			std::fprintf(g_event_log, " iop %llu", static_cast<unsigned long long>(psxRegs.cycle)); // (31/12) the IOP's cycle
			// (30/12) the first words it left there: the IOP's answers compared with the bench's own, word by word
			std::fprintf(g_event_log, " words");
			for (u32 k = 0; k < 4 && 4 * k < bytes; k++)
				std::fprintf(g_event_log, " %08x", memRead32((madr & 0x1FFFFFFu) + 4 * k));
			std::fprintf(g_event_log, "\n");
		}
		if (!g_watch_log || bytes == 0)
			return;
		const u32 lo = madr & 0x1FFFFFFu, hi = lo + bytes;
		for (const auto& mc : CBreakPoints::GetMemChecks(BREAKPOINT_EE))
		{
			if (!(mc.memCond & MEMCHECK_WRITE))
				continue;
			const u32 wlo = mc.start & 0x1FFFFFFu, whi = mc.end & 0x1FFFFFFu;
			if (lo < whi && wlo < hi)
			{
				const u32 at = std::max(lo, wlo) & ~3u;
				// (21/12) the word's source in the scratchpad, when the channel is fromSPR
				if (s_dma_src)
					std::fprintf(g_watch_log, "frame %u dma %s addr 0x%08x size %u value 0x%08x watch 0x%08x src 0x%08x\n",
						static_cast<u32>(g_FrameCount), channel, lo, bytes, memRead32(at), mc.start,
						0x70000000u | ((s_dma_src + (at - lo)) & 0x3FFFu));
				else
					std::fprintf(g_watch_log, "frame %u dma %s addr 0x%08x size %u value 0x%08x watch 0x%08x\n",
						static_cast<u32>(g_FrameCount), channel, lo, bytes, memRead32(at), mc.start);
			}
		}
	}

	void DmaWriteFromSpr(u32 madr, u32 bytes, u32 sadr)
	{
		s_dma_src = 0x80000000u | (sadr & 0x3FFF);
		DmaWrite(madr, bytes, "fromSPR");
		s_dma_src = 0;
	}

	void DmaRead(u32 madr, u32 bytes, const char* channel, const u32* data)
	{
		// (20/12, A1e) a transfer out of EE RAM (SIF1: the EE's requests to the IOP): its first 16 words (a SIF
		// command's header and, for an RPC call, its function number and send size)
		if (!g_event_log || !bytes)
			return;
		std::fprintf(g_event_log, "frame %u dma-out %s addr 0x%08x size %u words", static_cast<u32>(g_FrameCount),
			channel, madr, bytes);
		for (u32 k = 0; k < 16 && 4 * k < bytes; k++)
			std::fprintf(g_event_log, " %08x", data ? data[k] : memRead32(madr + 4 * k));
		std::fprintf(g_event_log, " cyc %llu iop %llu\n", static_cast<unsigned long long>(cpuRegs.cycle), static_cast<unsigned long long>(psxRegs.cycle));
	}

	void DmaDigest(const char* channel, bool chain, u32 madr, u32 qwc, u32 tadr, bool gif)
	{
		// (20/12, E13) a GIF or VIF1 transfer's digest at its start (the drawings, the models, the textures in them)
		if (!g_event_log)
			return;
		auto read = [](uint32_t a, uint8_t* out) {
			if (a & 0x80000000u)
			{
				std::memcpy(out, &eeMem->Scratch[a & 0x3FF0u], 16);
				return true;
			}
			a &= 0x01FFFFF0u;
			std::memcpy(out, &eeMem->Main[a], 16);
			return true;
		};
		const bench_dma::Digest d = bench_dma::walk(read, chain, madr, qwc, tadr, gif);
		std::fprintf(g_event_log, "frame %u draw %s qwords %u tags %u hash %016llx\n", static_cast<u32>(g_FrameCount),
			channel, d.qwords, d.tags, static_cast<unsigned long long>(d.hash));
		for (const auto& im : d.images)
			std::fprintf(g_event_log, "frame %u texture %s qwords %u hash %016llx\n", static_cast<u32>(g_FrameCount),
				channel, im.second, static_cast<unsigned long long>(im.first));
	}
} // namespace BozoBench
