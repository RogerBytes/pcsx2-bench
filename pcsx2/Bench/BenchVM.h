// SPDX-FileCopyrightText: 2026 RogerBytes
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "common/Pcsx2Defs.h"

namespace BozoBench
{
	/// Runs until the EE RAM word at `address`, masked, equals `value` at a vsync, or `max_frames` frames, then pauses.
	void RunUntil(u32 address, u32 mask, u32 value, u32 max_frames);
	/// True when the last RunUntil stopped on its word, false when it ran out of frames (or none ran).
	bool RunUntilMatched();
	/// Lockstep: the VM stays running but holds at each vsync until let through by Step. Unlimited speed while on.
	void SetLockstep(bool on);
	/// Lets N more frames through the lockstep hold.
	void Step(u32 frames);
	/// True while the CPU thread is held at a vsync by the lockstep.
	bool Held();
} // namespace BozoBench
