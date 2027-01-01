// SPDX-FileCopyrightText: 2026 RogerBytes
// SPDX-License-Identifier: GPL-3.0+

// The bench's log-only memchecks added and removed without CBreakPoints::Update(): its pause and resume of the VM
// released PCSX2 from the bench's hold at a vsync, the game then a frame further. The caller clears the CPU's caches
// itself. (Members of CBreakPoints, declared in DebugTools/Breakpoints.h.)

#include "DebugTools/Breakpoints.h"

void CBreakPoints::AddMemCheckQuiet(BreakPointCpu cpu, u32 start, u32 end, MemCheckCondition cond, MemCheckResult result)
{
	cleanupMemChecks_.clear();
	const size_t mc = FindMemCheck(cpu, start, end);
	if (mc == INVALID_MEMCHECK)
	{
		MemCheck check;
		check.start = start;
		check.end = end;
		check.memCond = cond;
		check.result = result;
		check.cpu = cpu;
		memChecks_.push_back(check);
	}
	else
	{
		memChecks_[mc].memCond = (MemCheckCondition)(memChecks_[mc].memCond | cond);
		memChecks_[mc].result = (MemCheckResult)(memChecks_[mc].result | result);
	}
}

void CBreakPoints::ClearAllMemChecksQuiet()
{
	cleanupMemChecks_.clear();
	memChecks_.clear();
}
