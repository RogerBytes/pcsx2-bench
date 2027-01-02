// SPDX-FileCopyrightText: 2026 RogerBytes
// SPDX-License-Identifier: GPL-3.0+

// The bench's frame-exact control of the VM: the lockstep (held at each vsync until let through, the VM running) and
// the run-until (run until a RAM word matches, then pause). Moved here unchanged from VMManager.cpp.

#include "Bench/Bench.h"
#include "Bench/BenchVM.h"

#include "Common.h"
#include "Memory.h"
#include "R5900.h"
#include "R3000A.h"
#include "Counters.h"
#include "IopCounters.h"
#include "VMManager.h"
#include "Config.h"
#include "Input/InputManager.h"
#include "Recording/InputRecording.h"

#include <atomic>
#include <chrono>
#include <cstring>
#include <cstdlib>
#include <thread>

namespace BozoBench
{
	static std::atomic<bool> s_lockstep{false};
	static std::atomic<u32> s_steps{0};
	static std::atomic<bool> s_held{false};
	// the run-until (PINE 0x28): the word, its mask and value, the frames left; matched once it stopped on it
	static bool s_until = false;
	static u32 s_until_address = 0, s_until_mask = 0, s_until_value = 0, s_until_left = 0;
	static bool s_until_matched = false;

	void VSyncOnCPUThread()
	{
		if (!s_until)
			return;
		const u32 at = s_until_address & (Ps2MemSize::MainRam - 4);
		u32 word;
		std::memcpy(&word, eeMem->Main + at, 4);
		const bool matched = (word & s_until_mask) == s_until_value;
		if (matched || s_until_left <= 1)
		{
			s_until = false;
			s_until_matched = matched;
			VMManager::SetState(VMState::Paused);
		}
		else
			s_until_left--;
	}

	static bool LockstepHold()
	{
		// (26/12) held at the end of the vsync's start (Counters.cpp, rcntUpdate_vSync), not inside VSyncOnCPUThread:
		// a state saved while held then has the whole vsync's start behind it. Returns whether it held.
		bool held = false;
		if (s_lockstep.load(std::memory_order_acquire))
		{
			// the frames let through one by one by Step; CPU-thread calls (states, RAM dumps, pad) served while held
			u32 steps = s_steps.load(std::memory_order_acquire);
			while (steps > 0 && !s_steps.compare_exchange_weak(steps, steps - 1, std::memory_order_acq_rel))
			{
			}
			if (steps == 0)
			{
				held = true;
				s_held.store(true, std::memory_order_release);
				while (s_lockstep.load(std::memory_order_acquire) && VMManager::GetState() == VMState::Running)
				{
					Host::PumpMessagesOnCPUThread();
					u32 now = s_steps.load(std::memory_order_acquire);
					if (now > 0 && s_steps.compare_exchange_strong(now, now - 1, std::memory_order_acq_rel))
						break;
					std::this_thread::sleep_for(std::chrono::microseconds(100));
				}
				s_held.store(false, std::memory_order_release);
			}
		}
		return held;
	}

	// (02/01/2027, B130-B137: a run from a state not the run that saved it, 12 words apart one vsync later, the game's
	// timer reads off; a state saved while held inside rcntUpdate, the rest of that update and of the event test not
	// done again after a load) the hold asked at the vsync's start, made at the end of the event test, when nothing of
	// it is left: a state saved there is where a loaded run resumes. Needs proper testing beside the old hold point.
	static bool s_hold_asked = false;

	// (02/01/2027, B139-B144: a run from a loaded state not the run that saved it, the game's timer reads a few cycles
	// off one vsync later) a load recomputes the counters' next events (cpuRcntSet) and runs an IOP counters' update
	// (psxRcntUpdate) at the moment of the load, which the saving run never did there: the counters, their next event
	// and the EE's and IOP's next event cycles as the state saved them, put back once the load is done. Needs proper
	// testing: a state saved, loaded and saved again must then hold the same values.
	static bool s_load_kept = false, s_psx_load_kept = false;
	static SyncCounter s_hsync, s_vsync;
	static u64 s_next_start, s_next_event;
	static s32 s_next_delta;
	static psxCounter s_psx_counters[NUM_COUNTERS];
	static u64 s_psx_next_start, s_psx_next_event;
	static s32 s_psx_next_delta;

	void RcntLoadKeep()
	{
		s_hsync = hsyncCounter;
		s_vsync = vsyncCounter;
		s_next_start = nextStartCounter;
		s_next_delta = nextDeltaCounter;
		s_next_event = cpuRegs.nextEventCycle;
		s_load_kept = true;
	}

	void PsxRcntLoadKeep()
	{
		std::memcpy(s_psx_counters, psxCounters, sizeof(s_psx_counters));
		s_psx_next_start = psxNextStartCounter;
		s_psx_next_delta = psxNextDeltaCounter;
		s_psx_next_event = psxRegs.iopNextEventCycle;
		s_psx_load_kept = true;
	}

	bool ReplayKeptOnLoad(bool replaying)
	{
		static const bool cut = [] { const char* e = std::getenv("BENCH_REPLAY_CUT"); return e && *e && *e != '0'; }();
		return replaying && !cut;
	}

	void LoadRestore()
	{
		if (s_load_kept)
		{
			hsyncCounter = s_hsync;
			vsyncCounter = s_vsync;
			nextStartCounter = s_next_start;
			nextDeltaCounter = s_next_delta;
			cpuRegs.nextEventCycle = s_next_event;
		}
		if (s_psx_load_kept)
		{
			std::memcpy(psxCounters, s_psx_counters, sizeof(s_psx_counters));
			psxNextStartCounter = s_psx_next_start;
			psxNextDeltaCounter = s_psx_next_delta;
			psxRegs.iopNextEventCycle = s_psx_next_event;
		}
		s_load_kept = s_psx_load_kept = false;
	}

	void VSyncHoldAsk()
	{
		s_hold_asked = true;
	}

	void VSyncHoldAsked()
	{
		if (!s_hold_asked)
			return;
		s_hold_asked = false;
		// (02/01/2027, B148: a run from a loaded state 925 words apart from the run that saved it 500 vsyncs later; the
		// same run with its compiled code thrown away at the state's vsync, 4 words) BENCH_CLEAR_EVERY=N: the compiled
		// code thrown away at every vsync multiple of N, in every run, before the hold (a state saved then loaded
		// resumes as the run that saved it: a load throws it away too). Needs proper testing.
		static const u32 clear_every = [] {
			const char* e = std::getenv("BENCH_CLEAR_EVERY");
			return e ? static_cast<u32>(std::strtoul(e, nullptr, 10)) : 0u;
		}();
		if (clear_every && (g_FrameCount % clear_every) == 0)
			VMManager::Internal::ClearCPUExecutionCaches();
		VSyncHold();
	}

	void VSyncHold()
	{
		// after a hold, the pad's input polled again (the bench's presses set while held). (01/01/2027, B059/B060: the
		// reference ended 26, then 69 vsyncs short of its recording, one frame for each hold) not through
		// PollInputOnCPUThread: it also steps the input recording's frame counter, so each hold skipped a frame of the
		// recording and the reference depended on how many states and pictures the bench took; the pad read again, the
		// recording's frame applied again (the same frame), its counter left as it is
		if (LockstepHold())
		{
			Host::PumpMessagesOnCPUThread();
			InputManager::PollSources();
			if (EmuConfig.EnableRecordingTools)
				g_InputRecording.handleControllerDataUpdate();
			if (VMManager::Internal::IsExecutionInterrupted())
				Cpu->ExitExecution();
		}
	}

	void RunUntil(u32 address, u32 mask, u32 value, u32 max_frames)
	{
		s_until_address = address;
		s_until_mask = mask;
		s_until_value = value;
		s_until_left = max_frames ? max_frames : 1;
		s_until_matched = false;
		s_until = true;
		VMManager::SetState(VMState::Running);
	}

	bool RunUntilMatched()
	{
		return s_until_matched;
	}

	void SetLockstep(bool on)
	{
		s_steps.store(0, std::memory_order_release);
		s_lockstep.store(on, std::memory_order_release);
		VMManager::SetLimiterMode(on ? LimiterModeType::Unlimited : LimiterModeType::Nominal);
		if (on && VMManager::GetState() == VMState::Paused)
			VMManager::SetState(VMState::Running);
	}

	void Step(u32 frames)
	{
		s_steps.fetch_add(frames, std::memory_order_acq_rel);
	}

	bool Held()
	{
		return s_held.load(std::memory_order_acquire);
	}
} // namespace BozoBench
