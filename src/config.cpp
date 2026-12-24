#include "config.h"

#include <Windows.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <mutex>
#include <string_view>
#include <type_traits>

namespace kpt {
namespace {

std::mutex g_configMutex;
ModConfig g_config;
std::string g_moduleDirectory;
std::string g_configPath;

template <typename T>
void ReadNumber(std::string_view value, T& field, T minimum, T maximum, int base = 10) {
    T parsed{};
    const char* end = value.data() + value.size();
    const auto result = [&] {
        if constexpr (std::is_floating_point_v<T>) {
            return std::from_chars(value.data(), end, parsed);
        } else {
            return std::from_chars(value.data(), end, parsed, base);
        }
    }();
    if (result.ec == std::errc{} && result.ptr == end && std::isfinite(parsed)) {
        field = std::clamp(parsed, minimum, maximum);
    }
}

bool StripHexPrefix(std::string_view& value) {
    if (value.size() < 2 || value[0] != '0' || (value[1] != 'x' && value[1] != 'X')) {
        return false;
    }
    value.remove_prefix(2);
    return true;
}

template <typename Visitor>
void VisitConfig(ModConfig& config, Visitor visit) {
    auto& t = config.trajectory;
    visit("General", "Enabled", config.enabled, false, true);
    visit("General", "HumanOnly", config.humanOnly, false, true);
    visit("General", "DebugView", config.debugView, false, true);
    visit("General", "ToggleKey", config.toggleKey, 0, 255);
    visit("General", "ReloadKey", config.reloadKey, 0, 255);
    visit("General", "DebugKey", config.debugKey, 0, 255);
    visit("General", "MaxCueBounces", t.maxCueBounces, 0, 8);
    visit("General", "MaxObjectBounces", t.maxObjectBounces, 0, 8);
    visit("General", "MaxComboDepth", t.maxComboDepth, 0, 8);
    visit("General", "MaxCueDeflectBounces", t.maxCueDeflectBounces, 0, 8);
    visit("General", "MaxCueDeflectLength", t.maxCueDeflectLength, 0.0f, 10.0f);
    visit("General", "LineThickness", config.lineThickness, 0.5f, 10.0f);
    visit("General", "ShowCuePath", t.showCuePath, false, true);
    visit("General", "ShowCueDeflection", t.showCueDeflection, false, true);
    visit("General", "ShowCueCarom", t.showCueCarom, false, true);
    visit("General", "ShowObjectDeflection", t.showObjectDeflection, false, true);
    visit("General", "ShowGhostBalls", t.showGhostBalls, false, true);
    visit("General", "HighlightPockets", t.highlightPockets, false, true);
    visit("General", "ShowStatusToast", config.showStatusToast, false, true);

    auto& c = config.colors;
    visit("Colors", "CuePath", c.cuePath, 0u, 0xFFFFFFFFu);
    visit("Colors", "ObjectPath", c.objectPath, 0u, 0xFFFFFFFFu);
    visit("Colors", "PocketHit", c.pocketHit, 0u, 0xFFFFFFFFu);
    visit("Colors", "ComboPath", c.comboPath, 0u, 0xFFFFFFFFu);
    visit("Colors", "CueDeflection", c.cueDeflection, 0u, 0xFFFFFFFFu);
    visit("Colors", "ScratchWarning", c.scratchWarning, 0u, 0xFFFFFFFFu);
    visit("Colors", "GhostBall", c.ghostBall, 0u, 0xFFFFFFFFu);
}

void WriteDefaults() {
    std::ofstream file(g_configPath);
    file.imbue(std::locale::classic());
    file << "; Kiwami Pool Trajectory\n"
            "; Switches use 0 or 1. Hotkeys use Windows virtual-key codes (0x74=F5, 0x75=F6, 0x76=F7).\n"
            "; Bounce and combo limits range from 0 to 8.\n"
            "; Line thickness is in pixels. Deflection length is in table units.\n"
            "[General]\n";
    ModConfig defaults;
    bool wroteColorHeader = false;
    VisitConfig(defaults, [&](const char*, const char* key, auto value, auto, auto max) {
        if constexpr (std::is_same_v<decltype(value), uint32_t>) {
            if (!wroteColorHeader) {
                file << "\n; Colors use RRGGBBAA, with FF for full opacity.\n[Colors]\n";
                wroteColorHeader = true;
            }
            file << key << '=' << std::uppercase << std::hex
                 << std::setfill('0') << std::setw(8) << value << '\n';
        } else if constexpr (std::is_same_v<decltype(value), int>) {
            if (max == 255) {
                file << key << "=0x" << std::uppercase << std::hex << value << std::dec << '\n';
            } else {
                file << key << '=' << std::dec << value << '\n';
            }
        } else {
            file << key << '=' << std::dec << value << '\n';
        }
    });
}

bool ReloadConfigLocked() {
    if (g_configPath.empty()) {
        return false;
    }
    const DWORD attributes = GetFileAttributesA(g_configPath.c_str());
    if (attributes == INVALID_FILE_ATTRIBUTES || (attributes & FILE_ATTRIBUTE_DIRECTORY)) {
        return false;
    }
    std::ifstream file(g_configPath);
    if (!file) {
        return false;
    }

    ModConfig next;
    VisitConfig(next, [](const char* section, const char* key, auto& field, auto min, auto max) {
        char buffer[128];
        const DWORD size = GetPrivateProfileStringA(
            section, key, "", buffer, sizeof(buffer), g_configPath.c_str());
        if (size == 0 || size == sizeof(buffer) - 1) {
            return;
        }
        std::string_view value(buffer, size);
        const auto start = value.find_first_not_of(" \t");
        if (start == std::string_view::npos) {
            return;
        }
        value = value.substr(start, value.find_last_not_of(" \t") - start + 1);

        if constexpr (std::is_same_v<decltype(min), bool>) {
            int enabled = field;
            ReadNumber(value, enabled, 0, 1);
            field = enabled != 0;
        } else if constexpr (std::is_same_v<decltype(min), uint32_t>) {
            if (value.front() == '#') {
                value.remove_prefix(1);
            } else {
                StripHexPrefix(value);
            }
            if (value.size() == 8) {
                ReadNumber(value, field, min, max, 16);
            }
        } else {
            const int base = max == 255 && StripHexPrefix(value) ? 16 : 10;
            ReadNumber(value, field, min, max, base);
        }
    });
    g_config = next;
    return true;
}

} // namespace

void InitConfig(void* hModule) {
    char filename[32768];
    const DWORD length = GetModuleFileNameA(static_cast<HMODULE>(hModule), filename, sizeof(filename));
    if (length == 0 || length >= sizeof(filename)) {
        return;
    }
    const std::string fullPath(filename, length);
    const auto separator = fullPath.find_last_of("\\/");
    if (separator == std::string::npos) {
        return;
    }

    const std::lock_guard lock(g_configMutex);
    g_moduleDirectory = fullPath.substr(0, separator);
    g_configPath = g_moduleDirectory + "\\KiwamiPoolTrajectory.ini";
    if (GetFileAttributesA(g_configPath.c_str()) == INVALID_FILE_ATTRIBUTES) {
        WriteDefaults();
    }
    ReloadConfigLocked();
}

bool ReloadConfig() {
    const std::lock_guard lock(g_configMutex);
    return ReloadConfigLocked();
}

ModConfig GetConfig() {
    const std::lock_guard lock(g_configMutex);
    return g_config;
}

void SetOverlayEnabled(bool enabled) {
    const std::lock_guard lock(g_configMutex);
    g_config.enabled = enabled;
}

void SetDebugView(bool enabled) {
    const std::lock_guard lock(g_configMutex);
    g_config.debugView = enabled;
}

std::string GetModuleDirectory() {
    const std::lock_guard lock(g_configMutex);
    return g_moduleDirectory;
}

std::string GetConfigPath() {
    const std::lock_guard lock(g_configMutex);
    return g_configPath;
}

uint32_t RgbaToImU32(uint32_t rgba) {
    return (rgba >> 24) | ((rgba >> 8) & 0x0000FF00u) |
           ((rgba << 8) & 0x00FF0000u) | (rgba << 24);
}

} // namespace kpt
