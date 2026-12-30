// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "BuildVersion.h"
#include "Common.h"
#include "Host.h"
#include "Elfheader.h"
#include "SaveState.h"
#include "PINE.h"
#include "MTGS.h"
#include "VMManager.h"
#include "vtlb.h"
#include "Memory.h"
#include "Counters.h"
#include "SIO/Pad/Pad.h"
#include "GS/GS.h"
#include "DebugTools/Breakpoints.h"
#include "Recording/InputRecording.h"

extern std::FILE* g_bench_watch_log;
extern u32 g_bench_watch_pc_lo, g_bench_watch_pc_hi;
extern std::FILE* g_bench_trace_log;
extern std::FILE* g_bench_event_log;
extern u32 g_bench_trace_lo, g_bench_trace_hi, g_bench_trace_f0, g_bench_trace_f1;
#include "common/Error.h"
#include "common/Threading.h"

#include <algorithm>
#include <atomic>
#include <vector>
#include <cstdio>
#include <cstdlib>
#include <span>
#include <sys/types.h>
#include <thread>

#include "fmt/format.h"

// (bench, 30/12) the SPU2's sound RAM (SPU2/defs.h, declared here alone)
extern s16 _spu2mem[0x200000 / sizeof(s16)];

#if defined(_WIN32)
#define read_portable(a, b, c) (recv(a, (char*)b, c, 0))
#define write_portable(a, b, c) (send(a, (const char*)b, c, 0))
#define safe_close_portable(a) \
	do \
	{ \
		if ((a) >= 0) \
		{ \
			closesocket((a)); \
			(a) = INVALID_SOCKET; \
		} \
	} while (0)
#include "common/RedtapeWindows.h"
#include <WinSock2.h>
#elif defined(__linux__) || defined(__FreeBSD__)
#define read_portable(a, b, c) (read(a, b, c))
#define write_portable(a, b, c) (send(a, b, c, MSG_NOSIGNAL))
#define safe_close_portable(a) \
	do \
	{ \
		if ((a) >= 0) \
		{ \
			close((a)); \
			(a) = -1; \
		} \
	} while (0)
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#else
#define read_portable(a, b, c) (read(a, b, c))
#define write_portable(a, b, c) (write(a, b, c))
#define safe_close_portable(a) \
	do \
	{ \
		if ((a) >= 0) \
		{ \
			close((a)); \
			(a) = -1; \
		} \
	} while (0)
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

#define PINE_EMULATOR_NAME "pcsx2"

#ifdef _WIN32

static bool InitializeWinsock()
{
	static bool initialized = false;
	if (initialized)
		return true;

	WSADATA wsa = {};
	if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0)
		return false;

	initialized = true;
	std::atexit([]() { WSACleanup(); });
	return true;
}

#endif

namespace PINEServer
{
	static std::thread s_thread;
	static int s_slot;

#ifdef _WIN32
	// windows claim to have support for AF_UNIX sockets but that is a blatant lie,
	// their SDK won't even run their own examples, so we go on TCP sockets.
	static SOCKET s_sock = INVALID_SOCKET;
	// the message socket used in thread's accept().
	static SOCKET s_msgsock = INVALID_SOCKET;
#else
	// absolute path of the socket. Stored in XDG_RUNTIME_DIR, if unset /tmp
	static std::string s_socket_name;
	static int s_sock = -1;
	// the message socket used in thread's accept().
	static int s_msgsock = -1;
#endif

	// Whether the socket processing thread should stop executing/is stopped.
	static std::atomic_bool s_end{true};

	/**
	 * Maximum memory used by an IPC message request.
	 * Equivalent to 50,000 Write64 requests.
	 */
#define MAX_IPC_SIZE 650000

	/**
	 * Maximum memory used by an IPC message reply.
	 * Equivalent to 50,000 Read64 replies.
	 */
#define MAX_IPC_RETURN_SIZE 450000

	/**
	 * IPC return buffer.
	 * A preallocated buffer used to store all IPC replies.
	 * to the size of 50.000 MsgWrite64 IPC calls.
	 */
	static std::vector<u8> s_ret_buffer;

	/**
	 * IPC messages buffer.
	 * A preallocated buffer used to store all IPC messages.
	 */
	static std::vector<u8> s_ipc_buffer;

	/**
	 * IPC Command messages opcodes.
	 * A list of possible operations possible by the IPC.
	 * Each one of them is what we call an "opcode" and is the first
	 * byte sent by the IPC to differentiate between commands.
	 */
	enum IPCCommand : unsigned char
	{
		MsgRead8 = 0, /**< Read 8 bit value to memory. */
		MsgRead16 = 1, /**< Read 16 bit value to memory. */
		MsgRead32 = 2, /**< Read 32 bit value to memory. */
		MsgRead64 = 3, /**< Read 64 bit value to memory. */
		MsgWrite8 = 4, /**< Write 8 bit value to memory. */
		MsgWrite16 = 5, /**< Write 16 bit value to memory. */
		MsgWrite32 = 6, /**< Write 32 bit value to memory. */
		MsgWrite64 = 7, /**< Write 64 bit value to memory. */
		MsgVersion = 8, /**< Returns PCSX2 version. */
		MsgSaveState = 9, /**< Saves a savestate. */
		MsgLoadState = 0xA, /**< Loads a savestate. */
		MsgTitle = 0xB, /**< Returns the game title. */
		MsgID = 0xC, /**< Returns the game ID. */
		MsgUUID = 0xD, /**< Returns the game UUID. */
		MsgGameVersion = 0xE, /**< Returns the game verion. */
		MsgStatus = 0xF, /**< Returns the emulator status. */
		// BozoEngine bench (20/12/2026): frame-exact control and whole-memory transfers, the stock opcodes untouched.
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
		MsgBenchDumpScratch = 0x36, /**< Writes the EE's scratchpad (16 KB) to a file (path), as DumpRam does EE RAM. */
		MsgBenchEvents = 0x35, /**< Logs the bench's events (disc reads, DMA into EE RAM) by frame to a file (path; empty: off). */
		MsgBenchRecordNew = 0x37, /**< (29/12) An input recording from power-on into a file (path): the VM reset, the pads recorded each frame. */
		MsgBenchRecordPlay = 0x38, /**< (29/12) An input recording played from power-on (path): the VM reset, the pads replayed. */
		MsgBenchRecordStop = 0x39, /**< (29/12) The input recording (recorded or played) stopped, its file closed. */
		MsgBenchDumpIop = 0x3A, /**< (30/12) Writes the IOP's RAM (2 MB) to a file (path), as DumpRam does EE RAM. */
		MsgBenchDumpSpu = 0x3B, /**< (30/12) Writes the SPU2's sound RAM (2 MB) to a file (path). */
		MsgBenchDumpIopHw = 0x3C, /**< (30/12) Writes the IOP's hardware registers page (64 KB, iopHw) to a file (path). */
		MsgUnimplemented = 0xFF /**< Unimplemented IPC message. */
	};

	/**
	 * Emulator status enum.
	 * A list of possible emulator statuses.
	 */
	enum EmuStatus : uint32_t
	{
		Running = 0, /**< Game is running */
		Paused = 1, /**< Game is paused */
		Shutdown = 2 /**< Game is shutdown */
	};

	/**
	 * IPC message buffer.
	 * A list of all needed fields to store an IPC message.
	 */
	struct IPCBuffer
	{
		int size; /**< Size of the buffer. */
		std::vector<u8> buffer; /**< Buffer. */
	};

	/**
	 * IPC result codes.
	 * A list of possible result codes the IPC can send back.
	 * Each one of them is what we call an "opcode" or "tag" and is the
	 * first byte sent by the IPC to differentiate between results.
	 */
	enum IPCResult : unsigned char
	{
		IPC_OK = 0, /**< IPC command successfully completed. */
		IPC_FAIL = 0xFF /**< IPC command failed to complete. */
	};

	// Thread used to relay IPC commands.
	void MainLoop();
	void ClientLoop();

	/**
	 * Internal function, Parses an IPC command.
	 * buf: buffer containing the IPC command.
	 * buf_size: size of the buffer announced.
	 * ret_buffer: buffer that will be used to send the reply.
	 * return value: IPCBuffer containing a buffer with the result
	 *               of the command and its size.
	 */
	static IPCBuffer ParseCommand(std::span<u8> buf, std::vector<u8>& ret_buffer, u32 buf_size);

	/**
	 * Formats an IPC buffer
	 * ret_buffer: return buffer to use.
	 * size: size of the IPC buffer.
	 * return value: buffer containing the status code allocated of size
	 */
	static std::vector<u8>& MakeOkIPC(std::vector<u8>& ret_buffer, uint32_t size);
	static std::vector<u8>& MakeFailIPC(std::vector<u8>& ret_buffer, uint32_t size);

	/**
	 * Initializes an open socket for IPC communication.
	 */
	bool AcceptClient();

	/**
	 * Converts a primitive value to bytes in little endian
	 * res_vector: the vector to modify
	 * res: the value to convert
	 * i: where to insert it into the vector
	 * NB: implicitely inlined
	 */
	template <typename T>
	static void ToResultVector(std::vector<u8>& res_vector, T res, int i)
	{
		memcpy(&res_vector[i], (char*)&res, sizeof(T));
	}

	/**
	 * Converts bytes in little endian to a primitive value
	 * span: the span to convert
	 * i: where to load it from the span
	 * return value: the converted value
	 * NB: implicitely inlined
	 */
	template <typename T>
	static T FromSpan(std::span<u8> span, int i)
	{
		return *(T*)(&span[i]);
	}

	/**
	 * Ensures an IPC message isn't too big.
	 * return value: false if checks failed, true otherwise.
	 */
	static inline bool SafetyChecks(u32 command_len, int command_size, u32 reply_len, int reply_size = 0, u32 buf_size = MAX_IPC_SIZE - 1)
	{
		return !((command_len + command_size) > buf_size ||
				 (reply_len + reply_size) >= MAX_IPC_RETURN_SIZE);
	}
} // namespace PINEServer

bool PINEServer::Initialize(int slot)
{
	s_end.store(false, std::memory_order_release);
	s_slot = slot;

#ifdef _WIN32
	if (!InitializeWinsock())
	{
		Console.WriteLn(Color_Red, "PINE: Cannot initialize winsock! Shutting down...");
		Deinitialize();
		return false;
	}

	s_sock = socket(AF_INET, SOCK_STREAM, 0);
	if ((s_sock == INVALID_SOCKET) || slot > 65536)
	{
		Console.WriteLn(Color_Red, "PINE: Cannot open socket! Shutting down...");
		Deinitialize();
		return false;
	}

	sockaddr_in server = {};
	server.sin_family = AF_INET;
	server.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // localhost only
	server.sin_port = htons(slot);

	if (bind(s_sock, (struct sockaddr*)&server, sizeof(server)) == SOCKET_ERROR)
	{
		Console.WriteLn(Color_Red, "PINE: Error while binding to socket! Shutting down...");
		Deinitialize();
		return false;
	}

#else
	char* runtime_dir = nullptr;
#ifdef __APPLE__
	runtime_dir = std::getenv("TMPDIR");
#else
	runtime_dir = std::getenv("XDG_RUNTIME_DIR");
#endif
	// fallback in case macOS or other OSes don't implement the XDG base
	// spec
	if (runtime_dir == nullptr)
		s_socket_name = "/tmp/" PINE_EMULATOR_NAME ".sock";
	else
	{
		s_socket_name = runtime_dir;
		s_socket_name += "/" PINE_EMULATOR_NAME ".sock";
	}

	if (slot != PINE_DEFAULT_SLOT)
		s_socket_name += "." + std::to_string(slot);

	struct sockaddr_un server;

	s_sock = socket(AF_UNIX, SOCK_STREAM, 0);
	if (s_sock < 0)
	{
		Console.WriteLn(Color_Red, "PINE: Cannot open socket! Shutting down...");
		Deinitialize();
		return false;
	}
	server.sun_family = AF_UNIX;
	StringUtil::Strlcpy(server.sun_path, s_socket_name, sizeof(server.sun_path));

	// we unlink the socket so that when releasing this thread the socket gets
	// freed even if we didn't close correctly the loop
	unlink(s_socket_name.c_str());
	if (bind(s_sock, (struct sockaddr*)&server, sizeof(struct sockaddr_un)))
	{
		Console.WriteLn(Color_Red, "PINE: Error while binding to socket! Shutting down...");
		Deinitialize();
		return false;
	}
#endif

	// maximum queue of 4096 commands before refusing, approximated to the
	// nearest legal value. We do not use SOMAXCONN as windows have this idea
	// that a "reasonable" value is 5, which is not.
	if (listen(s_sock, 4096))
	{
		Console.WriteLn(Color_Red, "PINE: Cannot listen for connections! Shutting down...");
		Deinitialize();
		return false;
	}

	// we allocate once buffers to not have to do mallocs for each IPC
	// request, as malloc is expansive when we optimize for µs.
	s_ret_buffer.resize(MAX_IPC_RETURN_SIZE);
	s_ipc_buffer.resize(MAX_IPC_SIZE);

	// we start the thread
	s_thread = std::thread(&PINEServer::MainLoop);

	return true;
}

bool PINEServer::IsInitialized()
{
	return !s_end.load(std::memory_order_acquire);
}

int PINEServer::GetSlot()
{
	return s_slot;
}

std::vector<u8>& PINEServer::MakeOkIPC(std::vector<u8>& ret_buffer, uint32_t size = 5)
{
	ToResultVector<uint32_t>(ret_buffer, size, 0);
	ret_buffer[4] = IPC_OK;
	return ret_buffer;
}

std::vector<u8>& PINEServer::MakeFailIPC(std::vector<u8>& ret_buffer, uint32_t size = 5)
{
	ToResultVector<uint32_t>(ret_buffer, size, 0);
	ret_buffer[4] = IPC_FAIL;
	return ret_buffer;
}

bool PINEServer::AcceptClient()
{
	s_msgsock = accept(s_sock, 0, 0);
	if (s_msgsock < 0)
	{
		// everything else is non recoverable in our scope
		// we also mark as recoverable socket errors where it would block a
		// non blocking socket, even though our socket is blocking, in case
		// we ever have to implement a non blocking socket.
#ifdef _WIN32
		const int errno_w = WSAGetLastError();
		if (!(errno_w == WSAECONNRESET || errno_w == WSAEINTR || errno_w == WSAEINPROGRESS || errno_w == WSAEMFILE || errno_w == WSAEWOULDBLOCK) && s_sock != INVALID_SOCKET)
			Console.Error("PINE: accept() returned error %d", errno_w);
#else
		if (!(errno == ECONNABORTED || errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) && s_sock >= 0)
			Console.Error("PINE: accept() returned error %d", errno);
#endif

		return false;
	}

#ifdef __APPLE__
	int nosigpipe = 1;
	setsockopt(s_msgsock, SOL_SOCKET, SO_NOSIGPIPE, &nosigpipe, sizeof(nosigpipe));
#endif

	// Gross C-style cast, but SOCKET is a handle on Windows.
	Console.WriteLn("PINE: New client with FD %d connected.", (int)s_msgsock);
	return true;
}

void PINEServer::MainLoop()
{
	Threading::SetNameOfCurrentThread("PINE Server");

	while (!s_end.load(std::memory_order_acquire))
	{
		if (!AcceptClient())
			continue;

		ClientLoop();

		Console.WriteLn("PINE: Client disconnected.");
		safe_close_portable(s_msgsock);
	}
}

void PINEServer::ClientLoop()
{
	while (!s_end.load(std::memory_order_acquire))
	{
		// either int or ssize_t depending on the platform, so we have to
		// use a bunch of auto
		auto receive_length = 0;
		auto end_length = 4;
		const std::span<u8> ipc_buffer_span(s_ipc_buffer);

		// while we haven't received the entire packet, maybe due to
		// socket datagram splittage, we continue to read
		while (receive_length < end_length)
		{
			const auto tmp_length = read_portable(s_msgsock, &ipc_buffer_span[receive_length], MAX_IPC_SIZE - receive_length);

			// we recreate the socket if an error happens
			if (tmp_length <= 0)
				return;

			receive_length += tmp_length;

			// if we got at least the final size then update
			if (end_length == 4 && receive_length >= 4)
			{
				end_length = FromSpan<u32>(ipc_buffer_span, 0);
				// we'd like to avoid a client trying to do OOB
				if (end_length > MAX_IPC_SIZE || end_length < 4)
				{
					receive_length = 0;
					break;
				}
			}
		}
		PINEServer::IPCBuffer res;

		// we remove 4 bytes to get the message size out of the IPC command
		// size in ParseCommand.
		// also, if we got a failed command, let's reset the state so we don't
		// end up deadlocking by getting out of sync, eg when a client
		// disconnects
		if (receive_length != 0)
		{
			res = ParseCommand(ipc_buffer_span.subspan(4), s_ret_buffer, (u32)end_length - 4);

			// if we cannot send back our answer restart the socket
			if (write_portable(s_msgsock, res.buffer.data(), res.size) < 0)
				return;
		}
	}
}

void PINEServer::Deinitialize()
{
	s_end.store(true, std::memory_order_release);

#ifndef _WIN32
	if (!s_socket_name.empty())
	{
		unlink(s_socket_name.c_str());
		s_socket_name = {};
	}
#endif

	// shutdown() is needed, otherwise accept() will still block.
#ifdef _WIN32
	if (s_sock != INVALID_SOCKET)
		shutdown(s_sock, SD_BOTH);
#else
	if (s_sock >= 0)
		shutdown(s_sock, SHUT_RDWR);
#endif

	safe_close_portable(s_sock);
	safe_close_portable(s_msgsock);

	if (s_thread.joinable())
		s_thread.join();
}

PINEServer::IPCBuffer PINEServer::ParseCommand(std::span<u8> buf, std::vector<u8>& ret_buffer, u32 buf_size)
{
	u32 ret_cnt = 5;
	u32 buf_cnt = 0;

	while (buf_cnt < buf_size)
	{
		if (!SafetyChecks(buf_cnt, 1, ret_cnt, 0, buf_size)) [[unlikely]]
			return IPCBuffer{5, MakeFailIPC(ret_buffer)};
		buf_cnt++;
		// example IPC messages: MsgRead/Write
		// refer to the client doc for more info on the format
		//         IPC Message event (1 byte)
		//         |  Memory address (4 byte)
		//         |  |           argument (VLE)
		//         |  |           |
		// format: XX YY YY YY YY ZZ ZZ ZZ ZZ
		//        reply code: 00 = OK, FF = NOT OK
		//        |  return value (VLE)
		//        |  |
		// reply: XX ZZ ZZ ZZ ZZ
		switch ((IPCCommand)buf[buf_cnt - 1])
		{
			case MsgRead8:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 1, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				const u8 res = vtlb_ramRead<mem8_t>(a);
				ToResultVector(ret_buffer, res, ret_cnt);
				ret_cnt += 1;
				buf_cnt += 4;
				break;
			}
			case MsgRead16:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 2, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				const u16 res = vtlb_ramRead<mem16_t>(a);
				ToResultVector(ret_buffer, res, ret_cnt);
				ret_cnt += 2;
				buf_cnt += 4;
				break;
			}
			case MsgRead32:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 4, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				const u32 res = vtlb_ramRead<mem32_t>(a);
				ToResultVector(ret_buffer, res, ret_cnt);
				ret_cnt += 4;
				buf_cnt += 4;
				break;
			}
			case MsgRead64:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 8, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				const u64 res = vtlb_ramRead<mem64_t>(a);
				ToResultVector(ret_buffer, res, ret_cnt);
				ret_cnt += 8;
				buf_cnt += 4;
				break;
			}
			case MsgWrite8:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 1 + 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				vtlb_ramWrite<mem8_t>(a, FromSpan<u8>(buf, buf_cnt + 4));
				buf_cnt += 5;
				break;
			}
			case MsgWrite16:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 2 + 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				vtlb_ramWrite<mem16_t>(a, FromSpan<u16>(buf, buf_cnt + 4));
				buf_cnt += 6;
				break;
			}
			case MsgWrite32:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4 + 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				vtlb_ramWrite<mem32_t>(a, FromSpan<u32>(buf, buf_cnt + 4));
				buf_cnt += 8;
				break;
			}
			case MsgWrite64:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 8 + 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				vtlb_ramWrite<mem64_t>(a, FromSpan<u64>(buf, buf_cnt + 4));
				buf_cnt += 12;
				break;
			}
			case MsgVersion:
			{
				u32 size = strlen(BuildVersion::GitRev) + 7;
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, size + 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, size, ret_cnt);
				ret_cnt += 4;
				snprintf(reinterpret_cast<char*>(&ret_buffer[ret_cnt]), size, "PCSX2 %s", BuildVersion::GitRev);
				ret_cnt += size;
				break;
			}
			case MsgSaveState:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 1, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				Host::RunOnCPUThread([slot = FromSpan<u8>(buf, buf_cnt)] {
					VMManager::SaveStateToSlot(slot, true, [slot](const std::string& error) {
						SaveState_ReportSaveErrorOSD(error, slot);
					});
				});
				buf_cnt += 1;
				break;
			}
			case MsgLoadState:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 1, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				Host::RunOnCPUThread([slot = FromSpan<u8>(buf, buf_cnt)] {
					Error state_error;
					if (!VMManager::LoadStateFromSlot(slot, false, &state_error))
						SaveState_ReportLoadErrorOSD(state_error.GetDescription(), slot, false);
				});
				buf_cnt += 1;
				break;
			}
			case MsgTitle:
			{
				if (!VMManager::HasValidVM())
					goto error;
				const std::string gameName = VMManager::GetTitle(false);
				const u32 size = gameName.size() + 1;
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, size + 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, size, ret_cnt);
				ret_cnt += 4;
				memcpy(&ret_buffer[ret_cnt], gameName.c_str(), size);
				ret_cnt += size;
				break;
			}
			case MsgID:
			{
				if (!VMManager::HasValidVM())
					goto error;
				const std::string gameSerial = VMManager::GetDiscSerial();
				const u32 size = gameSerial.size() + 1;
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, size + 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, size, ret_cnt);
				ret_cnt += 4;
				memcpy(&ret_buffer[ret_cnt], gameSerial.c_str(), size);
				ret_cnt += size;
				break;
			}
			case MsgUUID:
			{
				if (!VMManager::HasValidVM())
					goto error;
				const std::string crc = fmt::format("{:08x}", VMManager::GetDiscCRC());
				const u32 size = crc.size() + 1;
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, size + 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, size, ret_cnt);
				ret_cnt += 4;
				memcpy(&ret_buffer[ret_cnt], crc.c_str(), size);
				ret_cnt += size;
				break;
			}
			case MsgGameVersion:
			{
				if (!VMManager::HasValidVM())
					goto error;

				const std::string ElfVersion = VMManager::GetDiscVersion();
				const u32 size = ElfVersion.size() + 1;
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, size + 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, size, ret_cnt);
				ret_cnt += 4;
				memcpy(&ret_buffer[ret_cnt], ElfVersion.c_str(), size);
				ret_cnt += size;
				break;
			}
			case MsgStatus:
			{
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, 4, buf_size)) [[unlikely]]
					goto error;
				EmuStatus status;

				switch (VMManager::GetState())
				{
					case VMState::Running:
						status = EmuStatus::Running;
						break;
					case VMState::Paused:
						status = EmuStatus::Paused;
						break;
					default:
						status = EmuStatus::Shutdown;
						break;
				}

				ToResultVector(ret_buffer, status, ret_cnt);
				ret_cnt += 4;
				break;
			}
			case MsgBenchDumpRam:
			case MsgBenchSaveStateFile:
			case MsgBenchLoadStateFile:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 len = FromSpan<u32>(buf, buf_cnt);
				if (len == 0 || len > 4096 || !SafetyChecks(buf_cnt, 4 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[buf_cnt + 4]), len);
				buf_cnt += 4 + len;
				const IPCCommand op = (IPCCommand)buf[buf_cnt - 4 - len - 1];
				bool ok = false;
				if (op == MsgBenchDumpRam)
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
				else if (op == MsgBenchSaveStateFile)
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
				if (!ok)
					goto error;
				break;
			}
			case MsgBenchLoadRam:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 8, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 address = FromSpan<u32>(buf, buf_cnt);
				const u32 len = FromSpan<u32>(buf, buf_cnt + 4);
				if (len == 0 || len > 4096 || !SafetyChecks(buf_cnt, 8 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[buf_cnt + 8]), len);
				buf_cnt += 8 + len;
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
				if (!ok)
					goto error;
				break;
			}
			case MsgBenchFrameAdvance:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 n = FromSpan<u32>(buf, buf_cnt);
				buf_cnt += 4;
				Host::RunOnCPUThread([n] { VMManager::FrameAdvance(n ? n : 1); });
				break;
			}
			case MsgBenchPad:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 12, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 port = FromSpan<u32>(buf, buf_cnt);
				const u32 bind = FromSpan<u32>(buf, buf_cnt + 4);
				const float value = FromSpan<float>(buf, buf_cnt + 8);
				buf_cnt += 12;
				Host::RunOnCPUThread([port, bind, value] { Pad::SetControllerState(port, bind, value); }, true);
				break;
			}
			case MsgBenchSnapshot:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 len = FromSpan<u32>(buf, buf_cnt);
				if (len == 0 || len > 4096 || !SafetyChecks(buf_cnt, 4 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[buf_cnt + 4]), len);
				buf_cnt += 4 + len;
				// the GS thread's own call (from the CPU thread, as its hotkey does): never on the CPU thread itself
				Host::RunOnCPUThread([path] { MTGS::RunOnGSThread([path] { GSQueueSnapshot(path, 0); }); });
				break;
			}
			case MsgBenchRunUntil:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 16, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 address = FromSpan<u32>(buf, buf_cnt);
				const u32 mask = FromSpan<u32>(buf, buf_cnt + 4);
				const u32 value = FromSpan<u32>(buf, buf_cnt + 8);
				const u32 frames = FromSpan<u32>(buf, buf_cnt + 12);
				buf_cnt += 16;
				Host::RunOnCPUThread([address, mask, value, frames] { VMManager::BenchRunUntil(address, mask, value, frames); });
				break;
			}
			case MsgBenchRunUntilMatched:
			{
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, static_cast<u32>(VMManager::BenchRunUntilMatched() ? 1 : 0), ret_cnt);
				ret_cnt += 4;
				break;
			}
			case MsgBenchReadRanges:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 n = FromSpan<u32>(buf, buf_cnt);
				if (n == 0 || n > 65536 || !SafetyChecks(buf_cnt, 4 + 8 * n + 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				std::vector<std::pair<u32, u32>> ranges(n);
				for (u32 i = 0; i < n; i++)
					ranges[i] = {FromSpan<u32>(buf, buf_cnt + 4 + 8 * i), FromSpan<u32>(buf, buf_cnt + 8 + 8 * i)};
				const u32 at = buf_cnt + 4 + 8 * n;
				const u32 len = FromSpan<u32>(buf, at);
				if (len == 0 || len > 4096 || !SafetyChecks(at, 4 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[at + 4]), len);
				buf_cnt = at + 4 + len;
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
				if (!ok)
					goto error;
				break;
			}
			case MsgBenchWriteRanges:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 len = FromSpan<u32>(buf, buf_cnt);
				if (len == 0 || len > 4096 || !SafetyChecks(buf_cnt, 4 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[buf_cnt + 4]), len);
				buf_cnt += 4 + len;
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
				if (!ok)
					goto error;
				break;
			}
			case MsgBenchWatch:
			case MsgBenchWatchRead:
			{
				const IPCCommand watch_op = (IPCCommand)buf[buf_cnt - 1];
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 12, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 address = FromSpan<u32>(buf, buf_cnt);
				const u32 size = FromSpan<u32>(buf, buf_cnt + 4);
				const u32 len = FromSpan<u32>(buf, buf_cnt + 8);
				if (len == 0 || len > 4096 || !SafetyChecks(buf_cnt, 12 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[buf_cnt + 12]), len);
				buf_cnt += 12 + len;
				bool ok = false;
				const auto cond = (watch_op == MsgBenchWatchRead) ? MEMCHECK_READ : MEMCHECK_WRITE;
				Host::RunOnCPUThread([address, size, cond, &path, &ok] {
					if (!g_bench_watch_log)
						g_bench_watch_log = std::fopen(path.c_str(), "a");
					if (!g_bench_watch_log)
						return;
					std::setvbuf(g_bench_watch_log, nullptr, _IOLBF, 0);
					CBreakPoints::AddMemCheckQuiet(BREAKPOINT_EE, address, address + (size ? size : 4), cond, MEMCHECK_LOG);
					VMManager::Internal::ClearCPUExecutionCaches(); // the blocks compiled again with the check
					ok = true;
				}, true);
				if (!ok)
					goto error;
				break;
			}
			case MsgBenchWatchPc:
			{
				if (!SafetyChecks(buf_cnt, 8, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 lo = FromSpan<u32>(buf, buf_cnt);
				const u32 hi = FromSpan<u32>(buf, buf_cnt + 4);
				buf_cnt += 8;
				Host::RunOnCPUThread([lo, hi] {
					g_bench_watch_pc_lo = lo;
					g_bench_watch_pc_hi = hi;
					VMManager::Internal::ClearCPUExecutionCaches(); // the checks compiled again for the new range
				}, true);
				break;
			}
			case MsgBenchWatchClear:
			{
				Host::RunOnCPUThread([] {
					CBreakPoints::ClearAllMemChecksQuiet();
					VMManager::Internal::ClearCPUExecutionCaches();
					g_bench_watch_pc_lo = g_bench_watch_pc_hi = 0;
					if (g_bench_watch_log)
					{
						std::fclose(g_bench_watch_log);
						g_bench_watch_log = nullptr;
					}
				}, true);
				break;
			}
			case MsgBenchLockstep:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const bool on = FromSpan<u32>(buf, buf_cnt) != 0;
				buf_cnt += 4;
				Host::RunOnCPUThread([on] { VMManager::BenchSetLockstep(on); }, true);
				break;
			}
			case MsgBenchStep:
			{
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 n = FromSpan<u32>(buf, buf_cnt);
				buf_cnt += 4;
				VMManager::BenchStep(n ? n : 1);
				break;
			}
			case MsgBenchHeld:
			{
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, static_cast<u32>(VMManager::BenchHeld() ? 1 : 0), ret_cnt);
				ret_cnt += 4;
				break;
			}
			case MsgBenchTrace:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 20, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 lo = FromSpan<u32>(buf, buf_cnt);
				const u32 hi = FromSpan<u32>(buf, buf_cnt + 4);
				const u32 f0 = FromSpan<u32>(buf, buf_cnt + 8);
				const u32 f1 = FromSpan<u32>(buf, buf_cnt + 12);
				const u32 len = FromSpan<u32>(buf, buf_cnt + 16);
				if (len == 0 || len > 4096 || !SafetyChecks(buf_cnt, 20 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[buf_cnt + 20]), len);
				buf_cnt += 20 + len;
				bool ok = false;
				Host::RunOnCPUThread([lo, hi, f0, f1, &path, &ok] {
					if (g_bench_trace_log)
						std::fclose(g_bench_trace_log);
					g_bench_trace_log = std::fopen(path.c_str(), "w");
					if (!g_bench_trace_log)
						return;
					std::setvbuf(g_bench_trace_log, nullptr, _IOFBF, 1 << 20);
					g_bench_trace_lo = lo;
					g_bench_trace_hi = hi;
					g_bench_trace_f0 = f0;
					g_bench_trace_f1 = f1;
					VMManager::Internal::ClearCPUExecutionCaches(); // the range's blocks compiled again with the trace
					ok = true;
				}, true);
				if (!ok)
					goto error;
				break;
			}
			case MsgBenchTraceClear:
			{
				Host::RunOnCPUThread([] {
					g_bench_trace_lo = g_bench_trace_hi = 0;
					if (g_bench_trace_log)
					{
						std::fclose(g_bench_trace_log);
						g_bench_trace_log = nullptr;
					}
					if (VMManager::HasValidVM())
						VMManager::Internal::ClearCPUExecutionCaches();
				}, true);
				break;
			}
			case MsgBenchDumpIop:
			case MsgBenchDumpSpu:
			case MsgBenchDumpIopHw:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 len = FromSpan<u32>(buf, buf_cnt);
				if (len == 0 || len > 4096 || !SafetyChecks(buf_cnt, 4 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[buf_cnt + 4]), len);
				buf_cnt += 4 + len;
				const IPCCommand which = (IPCCommand)buf[buf_cnt - 4 - len - 1];
				bool ok = false;
				// on the CPU thread, between two of its steps, as DumpRam
				Host::RunOnCPUThread([path, which, &ok] {
					if (std::FILE* f = std::fopen(path.c_str(), "wb"))
					{
						const void* src = which == MsgBenchDumpSpu ? static_cast<const void*>(_spu2mem) :
						                  which == MsgBenchDumpIopHw ? static_cast<const void*>(iopHw) :
						                                               static_cast<const void*>(iopMem->Main);
						const size_t size = which == MsgBenchDumpSpu ? sizeof(_spu2mem) :
						                    which == MsgBenchDumpIopHw ? Ps2MemSize::IopHardware : Ps2MemSize::IopRam;
						ok = std::fwrite(src, 1, size, f) == size;
						ok = (std::fclose(f) == 0) && ok;
					}
				}, true);
				if (!ok)
					goto error;
				break;
			}
			case MsgBenchDumpScratch:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 len = FromSpan<u32>(buf, buf_cnt);
				if (len == 0 || len > 4096 || !SafetyChecks(buf_cnt, 4 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[buf_cnt + 4]), len);
				buf_cnt += 4 + len;
				bool ok = false;
				Host::RunOnCPUThread([path, &ok] {
					if (std::FILE* f = std::fopen(path.c_str(), "wb"))
					{
						ok = std::fwrite(eeMem->Scratch, 1, Ps2MemSize::Scratch, f) == Ps2MemSize::Scratch;
						std::fclose(f);
					}
				}, true);
				if (!ok)
					goto error;
				break;
			}
			case MsgBenchRecordNew:
			case MsgBenchRecordPlay:
			{
				// (29/12, the bench: PCSX2 the reference, the recordings made in it) PCSX2's own input recording, from
				// power-on, started or played without its window's dialogs
				const IPCCommand op = (IPCCommand)buf[buf_cnt - 1];
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 len = FromSpan<u32>(buf, buf_cnt);
				if (len == 0 || len > 4096 || !SafetyChecks(buf_cnt, 4 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[buf_cnt + 4]), len);
				buf_cnt += 4 + len;
				bool ok = false;
				Host::RunOnCPUThread([path, op, &ok] {
					if (g_InputRecording.isActive())
						g_InputRecording.stop();
					ok = op == MsgBenchRecordNew ? g_InputRecording.create(path, false, "bench") : g_InputRecording.play(path);
				}, true);
				if (!ok)
					goto error;
				break;
			}
			case MsgBenchRecordStop:
			{
				Host::RunOnCPUThread([] {
					if (g_InputRecording.isActive())
						g_InputRecording.stop();
				}, true);
				break;
			}
			case MsgBenchEvents:
			{
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 len = FromSpan<u32>(buf, buf_cnt);
				if (len > 4096 || !SafetyChecks(buf_cnt, 4 + len, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const std::string path(reinterpret_cast<const char*>(&buf[buf_cnt + 4]), len);
				buf_cnt += 4 + len;
				Host::RunOnCPUThread([path] {
					if (g_bench_event_log)
					{
						std::fclose(g_bench_event_log);
						g_bench_event_log = nullptr;
					}
					if (!path.empty())
					{
						g_bench_event_log = std::fopen(path.c_str(), "w");
						if (g_bench_event_log)
							std::setvbuf(g_bench_event_log, nullptr, _IOLBF, 0);
					}
				}, true);
				break;
			}
			case MsgBenchFrameCount:
			{
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, static_cast<u32>(g_FrameCount), ret_cnt);
				ret_cnt += 4;
				break;
			}
			default:
			{
			error:
				return IPCBuffer{5, MakeFailIPC(ret_buffer)};
			}
		}
	}
	return IPCBuffer{(int)ret_cnt, MakeOkIPC(ret_buffer, ret_cnt)};
}
