#include "memory.h"

#include <Windows.h>

#include <algorithm>
#include <charconv>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <share.h>
#include <sstream>
#include <vector>

namespace kpt {
namespace {

std::mutex g_logMutex;
std::unique_ptr<FILE, decltype(&std::fclose)> g_logFile(nullptr, &std::fclose);

void WriteLog(const char* level, const char* fmt, va_list args) {
    const std::lock_guard lock(g_logMutex);
    if (!g_logFile) {
        return;
    }
    FILE* file = g_logFile.get();
    SYSTEMTIME time{};
    GetLocalTime(&time);
    std::fprintf(file, "[%02d:%02d:%02d.%03d] [%s] ",
                 time.wHour, time.wMinute, time.wSecond, time.wMilliseconds, level);
    std::vfprintf(file, fmt, args);
    std::fputc('\n', file);
    std::fflush(file);
}

} // namespace

void InitLog(const std::string& logPath) {
    const std::lock_guard lock(g_logMutex);
    FILE* file = _fsopen(logPath.c_str(), "a", _SH_DENYNO);
    if (file) {
        g_logFile.reset(file);
    }
}

void LogInfo(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    WriteLog("INFO", fmt, args);
    va_end(args);
}

void LogError(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    WriteLog("ERR", fmt, args);
    va_end(args);
}

uintptr_t FindPatternInText(const char* pattern) {
    if (!pattern) {
        return 0;
    }
    std::istringstream input(pattern);
    std::vector<int> bytes;
    for (std::string token; input >> token;) {
        if (token == "?" || token == "??") {
            bytes.push_back(-1);
            continue;
        }
        unsigned byte = 0;
        const char* end = token.data() + token.size();
        const auto parsed = std::from_chars(token.data(), end, byte, 16);
        if (token.size() != 2 || parsed.ec != std::errc{} || parsed.ptr != end) {
            return 0;
        }
        bytes.push_back(static_cast<int>(byte));
    }
    if (bytes.empty()) {
        return 0;
    }

    const auto* base = reinterpret_cast<const uint8_t*>(GetModuleHandleA(nullptr));
    if (!base) {
        return 0;
    }
    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE || dos->e_lfanew < static_cast<LONG>(sizeof(*dos))) {
        return 0;
    }
    const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS*>(base + dos->e_lfanew);
    if (nt->Signature != IMAGE_NT_SIGNATURE) {
        return 0;
    }

    const auto* section = IMAGE_FIRST_SECTION(nt);
    const size_t imageSize = nt->OptionalHeader.SizeOfImage;
    constexpr char textName[IMAGE_SIZEOF_SHORT_NAME] = ".text";
    for (unsigned index = 0; index < nt->FileHeader.NumberOfSections; ++index, ++section) {
        if (std::memcmp(section->Name, textName, sizeof(textName)) != 0 ||
            section->VirtualAddress >= imageSize) {
            continue;
        }
        const auto* start = base + section->VirtualAddress;
        const size_t size = (std::min)(static_cast<size_t>(section->Misc.VirtualSize),
                                       imageSize - section->VirtualAddress);
        if (bytes.size() > size) {
            continue;
        }
        for (size_t offset = 0; offset <= size - bytes.size(); ++offset) {
            size_t i = 0;
            while (i < bytes.size() && (bytes[i] < 0 || start[offset + i] == bytes[i])) {
                ++i;
            }
            if (i == bytes.size()) {
                return reinterpret_cast<uintptr_t>(start + offset);
            }
        }
    }
    return 0;
}

uintptr_t ResolveRipRel(uintptr_t instrAddr, int dispOffset, int instrLen) {
    if (!instrAddr) {
        return 0;
    }
    int32_t displacement;
    std::memcpy(&displacement, reinterpret_cast<const void*>(instrAddr + dispOffset),
                sizeof(displacement));
    return instrAddr + instrLen + displacement;
}

} // namespace kpt
