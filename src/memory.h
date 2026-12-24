#pragma once

#include <cstdint>
#include <string>

namespace kpt {

void InitLog(const std::string& logPath);
void LogInfo(const char* fmt, ...);
void LogError(const char* fmt, ...);
uintptr_t FindPatternInText(const char* pattern);
uintptr_t ResolveRipRel(uintptr_t instrAddr, int dispOffset, int instrLen);

} // namespace kpt
