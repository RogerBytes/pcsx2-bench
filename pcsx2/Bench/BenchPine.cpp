// SPDX-FileCopyrightText: 2026 RogerBytes
// SPDX-License-Identifier: GPL-3.0+

// The bench's PINE commands (0x20 and up; PCSX2's own, below 0x20, untouched): frame-exact control and whole-memory
// transfers. PINE.cpp hands every command it does not know to PineCommand. Moved here unchanged from PINE.cpp.

#include "Bench/Bench.h"
#include "Bench/BenchVM.h"
#include "Bench/BenchWatch.h"

#include "Common.h"
#include "Counters.h"
#include "DebugTools/Breakpoints.h"
#include "GS/GS.h"
#include "Host.h"
#include "IopMem.h"
#include "MTGS.h"
#include "Memory.h"
#include "Recording/InputRecording.h"
#include "SIO/Pad/Pad.h"
#include "SaveState.h"
#include "VMManager.h"

#include <algorithm>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

// the SPU2's sound RAM (SPU2/defs.h, declared here alone)
extern s16 _spu2mem[0x200000 / sizeof(s16)];

namespace BozoBench
{
	enum PineCommandId : u8
	{
		MsgBenchDumpRam = 0x20, /**< Writes the EE's 32 MB of RAM to a file (path: u32 length + bytes). */
		MsgBenchLoadRam = 0x21, /**< Writes a file's bytes into EE RAM (u32 address, path). */
		MsgBenchFrameAdvance = 0x22, /**< Runs exactly N frames (u32) and pauses again. */
		MsgBenchFrameCount = 0x23, /**< Returns g_FrameCount (u32). */
		MsgBenchSaveStateFile = 0x24, /**< Saves a state to a file, returns once written (path). */
		MsgBenchLoadStateFile = 0x25, /**< Loads a state from a file, returns once loaded (path). */
		MsgBenchPad = 0x26, /**< Sets a pad binding (u32 port, u32 bind index, float value), as a button press would. */
		MsgBenchSnapshot = 0x27, /**< Queues the next presented frame's picture to a file (path). */
		MsgBenchRunUntil = 0x28, /**< Runs until (u32 address word & u32 mask) == u32 value at a vsync, u32 frames at most. */
		MsgBenchRunUntilMatched = 0x29, /**< Returns 1 when the last run-until stopped on its word, 0 otherwise (u32). */
		MsgBenchReadRanges = 0x2A, /**< Writes several RAM ranges into a file (u32 n, n x (u32 address, u32 size), path). */
		MsgBenchWriteRanges = 0x2B, /**< Writes into RAM the ranges a file holds (path; records u32 address, u32 size, bytes). */
		MsgBenchWatch = 0x2C, /**< Logs every EE store into a range to a file, not pausing (u32 address, u32 size, path). */
		MsgBenchWatchClear = 0x2D, /**< Ends the watches, closes their file. */
		MsgBenchWatchPc = 0x2E, /**< Logs only the watched accesses whose pc is in [u32 lo, u32 hi) (hi 0: all). */
		MsgBenchWatchRead = 0x2F, /**< Logs every EE load from a range to a file, not pausing (u32 address, u32 size, path). */
		MsgBenchLockstep = 0x30, /**< The VM held at each vsync, running, until let through (u32 on). */
		MsgBenchStep = 0x31, /**< Lets N frames (u32) through the lockstep hold. */
		MsgBenchHeld = 0x32, /**< Returns 1 while held at a vsync by the lockstep (u32). */
		MsgBenchTrace = 0x33, /**< Logs each instruction in [u32 lo, u32 hi) before it runs, frames [u32 f0, u32 f1], to a file (path). */
		MsgBenchTraceClear = 0x34, /**< Ends the instruction trace, closes its file. */
		MsgBenchEvents = 0x35, /**< Logs the bench's events (disc reads, DMA into EE RAM) by frame to a file (path; empty: off). */
		MsgBenchDumpScratch = 0x36, /**< Writes the EE's scratchpad (16 KB) to a file (path), as DumpRam does EE RAM. */
		MsgBenchRecordNew = 0x37, /**< An input recording from power-on into a file (path): the VM reset, the pads recorded each frame. */
		MsgBenchRecordPlay = 0x38, /**< An input recording played from power-on (path): the VM reset, the pads replayed. */
		MsgBenchRecordStop = 0x39, /**< The input recording (recorded or played) stopped, its file closed. */
		MsgBenchDumpIop = 0x3A, /**< Writes the IOP's RAM (2 MB) to a file (path), as DumpRam does EE RAM. */
		MsgBenchDumpSpu = 0x3B, /**< Writes the SPU2's sound RAM (2 MB) to a file (path). */
		MsgBenchDumpIopHw = 0x3C, /**< Writes the IOP's hardware registers page (64 KB, iopHw) to a file (path). */
	};

	namespace
	{
		// the same checks and conversions as PINE.cpp's own (PINEServer::SafetyChecks, FromSpan, ToResultVector)
		struct Message
		{
			u8* buf;
			u32& buf_cnt;
			u8* ret;
			u32& ret_cnt;
			u32 buf_size;
			u32 ret_size;

			bool Fits(u32 command_len, int command_size, u32 reply_len, int reply_size = 0) const
			{
				return !((command_len + command_size) > buf_size || (reply_len + reply_size) >= ret_size);
			}
			template <typename T>
			T Get(u32 i) const
			{
				T v;
				std::memcpy(&v, &buf[i], sizeof(T));
				return v;
			}
			template <typename T>
			void Put(T v)
			{
				std::memcpy(&ret[ret_cnt], &v, sizeof(T));
				ret_cnt += sizeof(T);
			}
			// a path: u32 length then its bytes, at buf_cnt + skip; false when it does not fit (or is empty, unless
			// allow_empty)
			bool Path(u32 skip, std::string& out, bool allow_empty = false) const
			{
				const u32 len = Get<u32>(buf_cnt + skip);
				if ((!allow_empty && len == 0) || len > 4096 || !Fits(buf_cnt, skip + 4 + len, ret_cnt, 0))
					return false;
				out.assign(reinterpret_cast<const char*>(&buf[buf_cnt + skip + 4]), len);
				buf_cnt += skip + 4 + len;
				return true;
			}
		};
	} // namespace

	bool PineCommand(u8 command, u8* buf, u32& buf_cnt, u8* ret, u32& ret_cnt, u32 buf_size, u32 ret_size)
	{
		Message m{buf, buf_cnt, ret, ret_cnt, buf_size, ret_size};
		switch (command)
		{
			case MsgBenchDumpRam:
			case MsgBenchSaveStateFile:
			case MsgBenchLoadStateFile:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 4, ret_cnt, 0))
					return false;
				std::string path;
				if (!m.Path(0, path))
					return false;
				bool ok = false;
				if (command == MsgBenchDumpRam)
				{
					// on the CPU thread, between two of its steps: the memory as the VM stands, not mid-frame
					Host::RunOnCPUThread([&path, &ok] {
						if (std::FILE* f = std::fopen(path.c_str(), "wb"))
						{
							ok = std::fwrite(eeMem->Main, 1, Ps2MemSize::MainRam, f) == Ps2MemSize::MainRam;
							ok = (std::fclose(f) == 0) && ok;
						}
					}, true);
				}
				else if (command == MsgBenchSaveStateFile)
				{
					Host::RunOnCPUThread([&path, &ok] {
						ok = true;
						VMManager::SaveState(path.c_str(), false, false, [&ok](const std::string&) { ok = false; });
					}, true);
					VMManager::WaitForSaveStateFlush();
				}
				else
				{
					Host::RunOnCPUThread([&path, &ok] { ok = VMManager::LoadState(path.c_str()); }, true);
				}
				return ok;
			}
			case MsgBenchLoadRam:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 8, ret_cnt, 0))
					return false;
				const u32 address = m.Get<u32>(buf_cnt);
				std::string path;
				if (!m.Path(4, path))
					return false;
				bool ok = false;
				Host::RunOnCPUThread([&path, &ok, address] {
					if (std::FILE* f = std::fopen(path.c_str(), "rb"))
					{
						const u32 at = address & (Ps2MemSize::MainRam - 1);
						const size_t room = Ps2MemSize::MainRam - at;
						const size_t got = std::fread(eeMem->Main + at, 1, room, f);
						std::fclose(f);
						ok = got > 0;
					}
				}, true);
				return ok;
			}
			case MsgBenchFrameAdvance:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 4, ret_cnt, 0))
					return false;
				const u32 n = m.Get<u32>(buf_cnt);
				buf_cnt += 4;
				Host::RunOnCPUThread([n] { VMManager::FrameAdvance(n ? n : 1); });
				return true;
			}
			case MsgBenchPad:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 12, ret_cnt, 0))
					return false;
				const u32 port = m.Get<u32>(buf_cnt);
				const u32 bind = m.Get<u32>(buf_cnt + 4);
				const float value = m.Get<float>(buf_cnt + 8);
				buf_cnt += 12;
				Host::RunOnCPUThread([port, bind, value] { Pad::SetControllerState(port, bind, value); }, true);
				return true;
			}
			case MsgBenchSnapshot:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 4, ret_cnt, 0))
					return false;
				std::string path;
				if (!m.Path(0, path))
					return false;
				// the GS thread's own call (from the CPU thread, as its hotkey does): never on the CPU thread itself
				Host::RunOnCPUThread([path] { MTGS::RunOnGSThread([path] { GSQueueSnapshot(path, 0); }); });
				return true;
			}
			case MsgBenchRunUntil:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 16, ret_cnt, 0))
					return false;
				const u32 address = m.Get<u32>(buf_cnt);
				const u32 mask = m.Get<u32>(buf_cnt + 4);
				const u32 value = m.Get<u32>(buf_cnt + 8);
				const u32 frames = m.Get<u32>(buf_cnt + 12);
				buf_cnt += 16;
				Host::RunOnCPUThread([address, mask, value, frames] { RunUntil(address, mask, value, frames); });
				return true;
			}
			case MsgBenchRunUntilMatched:
			{
				if (!m.Fits(buf_cnt, 0, ret_cnt, 4))
					return false;
				m.Put<u32>(RunUntilMatched() ? 1 : 0);
				return true;
			}
			case MsgBenchReadRanges:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 4, ret_cnt, 0))
					return false;
				const u32 n = m.Get<u32>(buf_cnt);
				if (n == 0 || n > 65536 || !m.Fits(buf_cnt, 4 + 8 * n + 4, ret_cnt, 0))
					return false;
				std::vector<std::pair<u32, u32>> ranges(n);
				for (u32 i = 0; i < n; i++)
					ranges[i] = {m.Get<u32>(buf_cnt + 4 + 8 * i), m.Get<u32>(buf_cnt + 8 + 8 * i)};
				std::string path;
				if (!m.Path(4 + 8 * n, path))
					return false;
				bool ok = false;
				Host::RunOnCPUThread([&ranges, &path, &ok] {
					if (std::FILE* f = std::fopen(path.c_str(), "wb"))
					{
						ok = true;
						for (const auto& [address, size] : ranges)
						{
							const u32 a = address & (Ps2MemSize::MainRam - 1);
							const u32 sz = std::min<u32>(size, Ps2MemSize::MainRam - a);
							ok = ok && std::fwrite(eeMem->Main + a, 1, sz, f) == sz;
						}
						ok = (std::fclose(f) == 0) && ok;
					}
				}, true);
				return ok;
			}
			case MsgBenchWriteRanges:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 4, ret_cnt, 0))
					return false;
				std::string path;
				if (!m.Path(0, path))
					return false;
				bool ok = false;
				Host::RunOnCPUThread([&path, &ok] {
					std::FILE* f = std::fopen(path.c_str(), "rb");
					if (!f)
						return;
					ok = true;
					u32 head[2];
					while (std::fread(head, 4, 2, f) == 2)
					{
						const u32 a = head[0] & (Ps2MemSize::MainRam - 1);
						const u32 sz = std::min<u32>(head[1], Ps2MemSize::MainRam - a);
						if (std::fread(eeMem->Main + a, 1, sz, f) != sz)
						{
							ok = false;
							break;
						}
						if (head[1] > sz)
							std::fseek(f, head[1] - sz, SEEK_CUR);
					}
					std::fclose(f);
				}, true);
				return ok;
			}
			case MsgBenchWatch:
			case MsgBenchWatchRead:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 12, ret_cnt, 0))
					return false;
				const u32 address = m.Get<u32>(buf_cnt);
				const u32 size = m.Get<u32>(buf_cnt + 4);
				std::string path;
				if (!m.Path(8, path))
					return false;
				bool ok = false;
				const auto cond = (command == MsgBenchWatchRead) ? MEMCHECK_READ : MEMCHECK_WRITE;
				Host::RunOnCPUThread([address, size, cond, &path, &ok] {
					if (!g_watch_log)
						g_watch_log = std::fopen(path.c_str(), "a");
					if (!g_watch_log)
						return;
					std::setvbuf(g_watch_log, nullptr, _IOLBF, 0);
					CBreakPoints::AddMemCheckQuiet(BREAKPOINT_EE, address, address + (size ? size : 4), cond, static_cast<MemCheckResult>(kMemcheckLog));
					VMManager::Internal::ClearCPUExecutionCaches(); // the blocks compiled again with the check
					ok = true;
				}, true);
				return ok;
			}
			case MsgBenchWatchPc:
			{
				if (!m.Fits(buf_cnt, 8, ret_cnt, 0))
					return false;
				const u32 lo = m.Get<u32>(buf_cnt);
				const u32 hi = m.Get<u32>(buf_cnt + 4);
				buf_cnt += 8;
				Host::RunOnCPUThread([lo, hi] {
					g_watch_pc_lo = lo;
					g_watch_pc_hi = hi;
					VMManager::Internal::ClearCPUExecutionCaches(); // the checks compiled again for the new range
				}, true);
				return true;
			}
			case MsgBenchWatchClear:
			{
				Host::RunOnCPUThread([] {
					CBreakPoints::ClearAllMemChecksQuiet();
					VMManager::Internal::ClearCPUExecutionCaches();
					g_watch_pc_lo = g_watch_pc_hi = 0;
					if (g_watch_log)
					{
						std::fclose(g_watch_log);
						g_watch_log = nullptr;
					}
				}, true);
				return true;
			}
			case MsgBenchLockstep:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 4, ret_cnt, 0))
					return false;
				const bool on = m.Get<u32>(buf_cnt) != 0;
				buf_cnt += 4;
				Host::RunOnCPUThread([on] { SetLockstep(on); }, true);
				return true;
			}
			case MsgBenchStep:
			{
				if (!m.Fits(buf_cnt, 4, ret_cnt, 0))
					return false;
				const u32 n = m.Get<u32>(buf_cnt);
				buf_cnt += 4;
				Step(n ? n : 1);
				return true;
			}
			case MsgBenchHeld:
			{
				if (!m.Fits(buf_cnt, 0, ret_cnt, 4))
					return false;
				m.Put<u32>(Held() ? 1 : 0);
				return true;
			}
			case MsgBenchTrace:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 20, ret_cnt, 0))
					return false;
				const u32 lo = m.Get<u32>(buf_cnt);
				const u32 hi = m.Get<u32>(buf_cnt + 4);
				const u32 f0 = m.Get<u32>(buf_cnt + 8);
				const u32 f1 = m.Get<u32>(buf_cnt + 12);
				std::string path;
				if (!m.Path(16, path))
					return false;
				bool ok = false;
				Host::RunOnCPUThread([lo, hi, f0, f1, &path, &ok] {
					if (g_trace_log)
						std::fclose(g_trace_log);
					g_trace_log = std::fopen(path.c_str(), "w");
					if (!g_trace_log)
						return;
					std::setvbuf(g_trace_log, nullptr, _IOFBF, 1 << 20);
					g_trace_lo = lo;
					g_trace_hi = hi;
					g_trace_f0 = f0;
					g_trace_f1 = f1;
					VMManager::Internal::ClearCPUExecutionCaches(); // the range's blocks compiled again with the trace
					ok = true;
				}, true);
				return ok;
			}
			case MsgBenchTraceClear:
			{
				Host::RunOnCPUThread([] {
					g_trace_lo = g_trace_hi = 0;
					if (g_trace_log)
					{
						std::fclose(g_trace_log);
						g_trace_log = nullptr;
					}
					if (VMManager::HasValidVM())
						VMManager::Internal::ClearCPUExecutionCaches();
				}, true);
				return true;
			}
			case MsgBenchDumpIop:
			case MsgBenchDumpSpu:
			case MsgBenchDumpIopHw:
			case MsgBenchDumpScratch:
			{
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 4, ret_cnt, 0))
					return false;
				std::string path;
				if (!m.Path(0, path))
					return false;
				bool ok = false;
				// on the CPU thread, between two of its steps, as DumpRam
				Host::RunOnCPUThread([path, command, &ok] {
					if (std::FILE* f = std::fopen(path.c_str(), "wb"))
					{
						if (command == MsgBenchDumpScratch)
						{
							ok = std::fwrite(eeMem->Scratch, 1, Ps2MemSize::Scratch, f) == Ps2MemSize::Scratch;
							std::fclose(f);
							return;
						}
						const void* src = command == MsgBenchDumpSpu ? static_cast<const void*>(_spu2mem) :
						                  command == MsgBenchDumpIopHw ? static_cast<const void*>(iopHw) :
						                                                  static_cast<const void*>(iopMem->Main);
						const size_t size = command == MsgBenchDumpSpu ? sizeof(_spu2mem) :
						                    command == MsgBenchDumpIopHw ? Ps2MemSize::IopHardware : Ps2MemSize::IopRam;
						ok = std::fwrite(src, 1, size, f) == size;
						ok = (std::fclose(f) == 0) && ok;
					}
				}, true);
				return ok;
			}
			case MsgBenchRecordNew:
			case MsgBenchRecordPlay:
			{
				// (29/12) PCSX2's own input recording, from power-on, started or played without its window's dialogs
				if (!VMManager::HasValidVM() || !m.Fits(buf_cnt, 4, ret_cnt, 0))
					return false;
				std::string path;
				if (!m.Path(0, path))
					return false;
				bool ok = false;
				Host::RunOnCPUThread([path, command, &ok] {
					if (g_InputRecording.isActive())
						g_InputRecording.stop();
					ok = command == MsgBenchRecordNew ? g_InputRecording.create(path, false, "bench") : g_InputRecording.play(path);
				}, true);
				return ok;
			}
			case MsgBenchRecordStop:
			{
				Host::RunOnCPUThread([] {
					if (g_InputRecording.isActive())
						g_InputRecording.stop();
				}, true);
				return true;
			}
			case MsgBenchEvents:
			{
				if (!m.Fits(buf_cnt, 4, ret_cnt, 0))
					return false;
				std::string path;
				if (!m.Path(0, path, true))
					return false;
				Host::RunOnCPUThread([path] {
					if (g_event_log)
					{
						std::fclose(g_event_log);
						g_event_log = nullptr;
					}
					if (!path.empty())
					{
						g_event_log = std::fopen(path.c_str(), "w");
						if (g_event_log)
							std::setvbuf(g_event_log, nullptr, _IOLBF, 0);
					}
				}, true);
				return true;
			}
			case MsgBenchFrameCount:
			{
				if (!m.Fits(buf_cnt, 0, ret_cnt, 4))
					return false;
				m.Put<u32>(static_cast<u32>(g_FrameCount));
				return true;
			}
			default:
				return false;
		}
	}
} // namespace BozoBench
