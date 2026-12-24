#include "game_data.h"

#include "config.h"
#include "memory.h"

#include <Windows.h>
#include <MinHook.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <type_traits>

namespace kpt {
namespace {

using GuideDraw = void(__fastcall*)(void*);
using GetTableOrigin = const float*(__fastcall*)();

std::recursive_mutex g_hookMutex;
std::mutex g_snapshotMutex;
PoolFrameSnapshot g_snapshot{};
void* const* g_mgrSlot = nullptr;
GetTableOrigin g_getTableOrigin = nullptr;
GuideDraw oGuideDraw = nullptr;
void* g_guideDrawTarget = nullptr;
bool g_hookEnabled = false;
bool g_loggedDirectionMismatch = false;

static_assert(std::is_trivially_copyable_v<PoolFrameSnapshot>);

template <typename T>
T Read(const uint8_t* address, size_t offset) {
    T value;
    std::memcpy(&value, address + offset, sizeof(value));
    return value;
}

Vec3 ReadVec3(const uint8_t* address) {
    return {Read<float>(address, 0), Read<float>(address, 4), Read<float>(address, 8)};
}

void CaptureSnapshot(const uint8_t* sim, bool humanOnly, PoolFrameSnapshot& frame) {
    auto* mgr = g_mgrSlot ? static_cast<const uint8_t*>(*g_mgrSlot) : nullptr;
    if (!mgr || !sim) {
        return;
    }

    const auto sampleCount = Read<uint32_t>(sim, 0x10D8);
    const auto endpointIdx = Read<int32_t>(sim, 0x10DC);
    const auto flag1 = Read<uint32_t>(sim, 0x10E0);
    const auto flag2 = Read<uint32_t>(sim, 0x1100);
    frame.simFlags1100 = flag2;
    const auto* subFlagPtr = Read<const uint32_t*>(sim, 0x160);
    const bool forceShow = Read<uint8_t>(mgr, 0xCF4) != 0;
    frame.nativeVisible = sampleCount > 0 &&
        (forceShow || (flag1 != 0 && (flag2 == 0 || (subFlagPtr && *subFlagPtr != 0))));
    frame.currentPlayer = Read<uint32_t>(sim, 0x18C);
    frame.playerKind = frame.currentPlayer < 2
        ? Read<uint8_t>(mgr, 0xCDE + frame.currentPlayer)
        : 1;
    if (!frame.nativeVisible || (humanOnly && frame.playerKind != 0)) {
        return;
    }

    frame.cueIdx = Read<uint32_t>(sim, 0x148);
    if (frame.cueIdx >= frame.balls.size()) {
        return;
    }
    frame.rules = Read<uint8_t>(mgr, 0xCDA);
    frame.aimYaw = Read<float>(sim, 0x10F8);
    std::memcpy(&frame.aimYawBits, &frame.aimYaw, sizeof(uint32_t));
    frame.aimDir = {-std::cos(frame.aimYaw), std::sin(frame.aimYaw)};
    frame.englishX = Read<float>(sim, 0x132C);
    frame.englishY = Read<float>(sim, 0x1330);

    const float* origin = g_getTableOrigin();
    if (!origin) {
        return;
    }
    frame.tableOrigin = {origin[0], origin[1], origin[2]};

    for (size_t i = 0; i < frame.balls.size(); ++i) {
        const auto* ball = sim + 0x2700 + i * 0x130;
        auto& state = frame.balls[i];
        state.pos = {Read<float>(ball, 0x30), Read<float>(ball, 0x38)};
        state.y = Read<float>(ball, 0x34);
        state.number = Read<uint8_t>(ball, 0x80);
        state.active = (Read<uint8_t>(ball, 0x82) & 0x30) == 0x10;
    }

    frame.nativeSampleCount = (std::min)(sampleCount, 255u);
    const auto* samples = sim + 0x1D0;
    if (frame.nativeSampleCount >= 2) {
        const Vec3 first = ReadVec3(samples);
        const Vec3 second = ReadVec3(samples + 0x10);
        const float x = second.x - first.x;
        const float z = second.z - first.z;
        const float length = std::hypot(x, z);
        if (std::isfinite(length) && length > 0.0f) {
            frame.nativeDir = {x / length, z / length};
            frame.hasNativeDir = true;
        }
    }
    frame.nativeEndpointIdx = endpointIdx;
    const uint32_t sampleIndex = endpointIdx >= 0 &&
            static_cast<uint32_t>(endpointIdx) < frame.nativeSampleCount
        ? static_cast<uint32_t>(endpointIdx)
        : frame.nativeSampleCount - 1;
    frame.nativeEndpointLocal = ReadVec3(samples + sampleIndex * 0x10);

    const auto* cam = Read<const uint8_t*>(mgr, 0x2F0);
    if (!cam) {
        return;
    }
    std::memcpy(frame.view, cam + 0x110, sizeof(frame.view));
    std::memcpy(frame.proj, cam + 0x150, sizeof(frame.proj));
    for (size_t row = 0; row < 4; ++row) {
        for (size_t column = 0; column < 4; ++column) {
            float value = 0.0f;
            for (size_t k = 0; k < 4; ++k) {
                value += frame.view[row * 4 + k] * frame.proj[k * 4 + column];
            }
            frame.viewProj[row * 4 + column] = value;
        }
    }

    frame.timestampMs = GetTickCount64();
    frame.valid = true;
}

void CaptureSnapshotGuarded(const uint8_t* sim, bool humanOnly, PoolFrameSnapshot& frame) {
    __try {
        CaptureSnapshot(sim, humanOnly, frame);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        frame.valid = false;
    }
}

void __fastcall hkGuideDraw(void* sim) {
    const std::lock_guard hookLock(g_hookMutex);
    oGuideDraw(sim);
    if (!g_hookEnabled) {
        return;
    }

    PoolFrameSnapshot frame{};
    CaptureSnapshotGuarded(static_cast<const uint8_t*>(sim), GetConfig().humanOnly, frame);
    {
        const std::lock_guard snapshotLock(g_snapshotMutex);
        if (frame.valid && g_snapshot.valid) {
            const float dYawRad = frame.aimYaw - g_snapshot.aimYaw;
            frame.deltaYawDeg = dYawRad * 57.2957795f;
            for (size_t i = 0; i < frame.balls.size(); ++i) {
                const auto& ball = frame.balls[i];
                const auto& previousBall = g_snapshot.balls[i];
                if (ball.active && previousBall.active) {
                    const float delta = std::hypot(ball.pos.x - previousBall.pos.x,
                                                   ball.pos.z - previousBall.pos.z);
                    frame.maxBallDelta = (std::max)(frame.maxBallDelta, delta);
                }
            }
            for (size_t k = 0; k < 16; ++k) {
                const float delta = std::fabs(frame.viewProj[k] - g_snapshot.viewProj[k]);
                frame.maxCamDelta = (std::max)(frame.maxCamDelta, delta);
            }
            const float absDYaw = std::fabs(dYawRad);
            frame.driftFrames = (absDYaw > 0.0f && absDYaw < 5e-4f) ? (g_snapshot.driftFrames + 1) : 0;
        }
        g_snapshot = frame;
    }
    if (frame.driftFrames == 30) {
        LogInfo("Detected steady micro-drift in aimYaw: bits=0x%08X dYaw=%.6f deg/f ovh=%u dBall=%.6f dCam=%.6f",
                frame.aimYawBits, frame.deltaYawDeg, frame.simFlags1100, frame.maxBallDelta, frame.maxCamDelta);
    }
    if (frame.valid && frame.hasNativeDir && !g_loggedDirectionMismatch) {
        const float dot = frame.aimDir.x * frame.nativeDir.x + frame.aimDir.z * frame.nativeDir.z;
        if (dot < 0.99f) {
            g_loggedDirectionMismatch = true;
            LogInfo("Aim direction differs from native guide (dot=%.4f)", dot);
        }
    }
}

struct ClipPoint {
    float x;
    float y;
    float z;
    float w;
};

constexpr float kMinimumSegmentW = 0.05f;

ClipPoint ToClip(const float vp[16], Vec3 p) {
    return {
        p.z * vp[8]  + p.x * vp[0] + p.y * vp[4] + vp[12],
        p.z * vp[9]  + p.x * vp[1] + p.y * vp[5] + vp[13],
        p.z * vp[10] + p.x * vp[2] + p.y * vp[6] + vp[14],
        p.z * vp[11] + p.x * vp[3] + p.y * vp[7] + vp[15],
    };
}

bool IsFinite(ClipPoint p) {
    return std::isfinite(p.x) && std::isfinite(p.y) &&
           std::isfinite(p.z) && std::isfinite(p.w);
}

ScreenPoint ToScreen(ClipPoint p, float width, float height) {
    return {(p.x / p.w * 0.5f + 0.5f) * width,
            (0.5f - p.y / p.w * 0.5f) * height};
}

bool IsFinite(ScreenPoint point) {
    return std::isfinite(point.x) && std::isfinite(point.y);
}

void ClipToMinimumW(ClipPoint& behind, ClipPoint inFront) {
    const double t = (kMinimumSegmentW - static_cast<double>(behind.w)) /
                     (static_cast<double>(inFront.w) - behind.w);
    behind.x = static_cast<float>(std::lerp(static_cast<double>(behind.x), static_cast<double>(inFront.x), t));
    behind.y = static_cast<float>(std::lerp(static_cast<double>(behind.y), static_cast<double>(inFront.y), t));
    behind.z = static_cast<float>(std::lerp(static_cast<double>(behind.z), static_cast<double>(inFront.z), t));
    behind.w = kMinimumSegmentW;
}

} // namespace

bool InstallGameHooks() {
    const std::lock_guard lock(g_hookMutex);
    if (g_hookEnabled) {
        return true;
    }
    const auto mgr = FindPatternInText("48 89 35 ? ? ? ? E8 ? ? ? ? 48 8B C8 E8");
    const auto guide = FindPatternInText("40 53 48 83 EC 60 48 8B D9 E8 D2 5B 00 00 85 C0 75 24 39");
    const auto origin = FindPatternInText(
        "48 83 EC 28 E8 ? ? ? ? 85 C0 74 0B FF C8 48 8D 05 ? ? ? ? 74 07 48 8D 05 ? ? ? ?");
    if (!mgr || !guide || !origin) {
        LogError("Game signatures missing (manager: %s, guide draw: %s, table origin: %s)",
                 mgr ? "found" : "missing", guide ? "found" : "missing",
                 origin ? "found" : "missing");
        return false;
    }

    auto* target = reinterpret_cast<void*>(guide);
    g_mgrSlot = reinterpret_cast<void* const*>(ResolveRipRel(mgr, 3, 7));
    g_getTableOrigin = reinterpret_cast<GetTableOrigin>(origin);
    LogInfo("Resolved manager slot=%p, guide draw=%p, table origin=%p",
            const_cast<void*>(static_cast<const void*>(g_mgrSlot)), target,
            reinterpret_cast<void*>(origin));

    if (!g_guideDrawTarget) {
        void* original = nullptr;
        const auto status = MH_CreateHook(target, reinterpret_cast<void*>(&hkGuideDraw), &original);
        if (status != MH_OK) {
            LogError("Could not create guide draw hook: %s", MH_StatusToString(status));
            return false;
        }
        oGuideDraw = reinterpret_cast<GuideDraw>(original);
        g_guideDrawTarget = target;
    }

    const auto status = MH_EnableHook(g_guideDrawTarget);
    if (status != MH_OK) {
        LogError("Could not enable guide draw hook: %s", MH_StatusToString(status));
        const auto removeStatus = MH_RemoveHook(g_guideDrawTarget);
        if (removeStatus == MH_OK || removeStatus == MH_ERROR_NOT_CREATED) {
            oGuideDraw = reinterpret_cast<GuideDraw>(g_guideDrawTarget);
            g_guideDrawTarget = nullptr;
        } else {
            LogError("Could not roll back guide draw hook: %s", MH_StatusToString(removeStatus));
        }
        return false;
    }

    g_hookEnabled = true;
    return true;
}

void RemoveGameHooks() {
    const std::lock_guard hookLock(g_hookMutex);
    if (g_guideDrawTarget) {
        const auto status = MH_DisableHook(g_guideDrawTarget);
        if (status != MH_OK && status != MH_ERROR_DISABLED && status != MH_ERROR_NOT_CREATED) {
            LogError("Could not disable guide draw hook: %s", MH_StatusToString(status));
        } else {
            const auto removeStatus = MH_RemoveHook(g_guideDrawTarget);
            if (removeStatus == MH_OK || removeStatus == MH_ERROR_NOT_CREATED) {
                // A detour already waiting for the lock can now call the restored target.
                oGuideDraw = reinterpret_cast<GuideDraw>(g_guideDrawTarget);
                g_guideDrawTarget = nullptr;
            } else {
                LogError("Could not remove guide draw hook: %s", MH_StatusToString(removeStatus));
            }
        }
    }
    g_hookEnabled = false;
    const std::lock_guard snapshotLock(g_snapshotMutex);
    g_snapshot = {};
}

bool GetLatestSnapshot(PoolFrameSnapshot& out, uint64_t maxAgeMs) {
    const std::lock_guard lock(g_snapshotMutex);
    if (!g_snapshot.valid || GetTickCount64() - g_snapshot.timestampMs > maxAgeMs) {
        return false;
    }
    out = g_snapshot;
    return true;
}

bool WorldToScreen(const float vp[16], Vec3 worldPos, float screenW, float screenH,
                   float& outX, float& outY) {
    const ClipPoint clip = ToClip(vp, worldPos);
    if (!IsFinite(clip) || clip.w <= 0.001f) {
        return false;
    }
    const ScreenPoint point = ToScreen(clip, screenW, screenH);
    if (!IsFinite(point)) {
        return false;
    }
    outX = point.x;
    outY = point.y;
    return true;
}

bool ProjectSegmentClipped(const float vp[16], Vec3 a, Vec3 b, float screenW, float screenH,
                           ScreenPoint& outA, ScreenPoint& outB) {
    ClipPoint first = ToClip(vp, a);
    ClipPoint second = ToClip(vp, b);
    if (!IsFinite(first) || !IsFinite(second) ||
        (first.w < kMinimumSegmentW && second.w < kMinimumSegmentW)) {
        return false;
    }
    if (first.w < kMinimumSegmentW) {
        ClipToMinimumW(first, second);
    } else if (second.w < kMinimumSegmentW) {
        ClipToMinimumW(second, first);
    }

    const ScreenPoint screenA = ToScreen(first, screenW, screenH);
    const ScreenPoint screenB = ToScreen(second, screenW, screenH);
    if (!IsFinite(screenA) || !IsFinite(screenB)) {
        return false;
    }
    outA = screenA;
    outB = screenB;
    return true;
}

} // namespace kpt
