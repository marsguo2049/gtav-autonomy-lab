#pragma once

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include <atomic>
#include <cstdio>
#include <string>

namespace deepgtav_diag {

inline std::atomic<unsigned long long>& frameCounter() {
	static std::atomic<unsigned long long> counter(0);
	return counter;
}

inline unsigned long long beginFrame() {
	return frameCounter().fetch_add(1, std::memory_order_relaxed) + 1;
}

inline unsigned long long currentFrame() {
	return frameCounter().load(std::memory_order_relaxed);
}

inline void write(const char* stage, const char* event, const std::string& detail = std::string()) {
	SYSTEMTIME now;
	GetLocalTime(&now);

	char line[4096];
	const int length = _snprintf_s(
		line,
		sizeof(line),
		_TRUNCATE,
		"%04u-%02u-%02uT%02u:%02u:%02u.%03u|tick_ms=%llu|tid=%lu|frame=%llu|stage=%s|event=%s|detail=%s\r\n",
		now.wYear,
		now.wMonth,
		now.wDay,
		now.wHour,
		now.wMinute,
		now.wSecond,
		now.wMilliseconds,
		static_cast<unsigned long long>(GetTickCount64()),
		static_cast<unsigned long>(GetCurrentThreadId()),
		currentFrame(),
		stage,
		event,
		detail.c_str());

	if (length <= 0) return;

	HANDLE file = CreateFileA(
		"DeepGTAV_diagnostic.log",
		FILE_APPEND_DATA,
		FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
		nullptr,
		OPEN_ALWAYS,
		FILE_ATTRIBUTE_NORMAL,
		nullptr);
	if (file == INVALID_HANDLE_VALUE) return;

	DWORD written = 0;
	WriteFile(file, line, static_cast<DWORD>(length), &written, nullptr);
	FlushFileBuffers(file);
	CloseHandle(file);
}

} // namespace deepgtav_diag
