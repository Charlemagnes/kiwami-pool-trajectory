#pragma once

#include "trajectory.h"

#include <cstdint>
#include <string>

namespace kpt {

struct ColorConfig {
    uint32_t cuePath = 0xFFFFFFFFu;
    uint32_t objectPath = 0x00E5FFFFu;
    uint32_t pocketHit = 0x39FF14FFu;
    uint32_t comboPath = 0xFFD166FFu;
    uint32_t cueDeflection = 0xC8A2FFFFu;
    uint32_t scratchWarning = 0xFF3B30FFu;
    uint32_t ghostBall = 0xFFFFFFFFu;
};

struct ModConfig {
    bool enabled = true;
    bool humanOnly = true;
    bool debugView = false;
    int toggleKey = 0x74;
    int reloadKey = 0x75;
    int debugKey = 0x76;
    float lineThickness = 2.5f;
    bool showStatusToast = true;
    TrajectoryConfig trajectory{};
    ColorConfig colors{};
};

void InitConfig(void* hModule);
bool ReloadConfig();
ModConfig GetConfig();
void SetOverlayEnabled(bool enabled);
void SetDebugView(bool enabled);
std::string GetModuleDirectory();
std::string GetConfigPath();
uint32_t RgbaToImU32(uint32_t rrggbbaa);

} // namespace kpt
