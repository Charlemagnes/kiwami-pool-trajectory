#pragma once

#include "trajectory.h"

#include <array>
#include <cstdint>

namespace kpt {

struct Vec3 {
    float x = 0;
    float y = 0;
    float z = 0;
};

struct ScreenPoint {
    float x = 0;
    float y = 0;
};

struct PoolFrameSnapshot {
    bool valid = false;
    uint64_t timestampMs = 0;
    std::array<BallState, 16> balls{};
    uint32_t cueIdx = 0;
    uint8_t rules = 0;
    uint32_t currentPlayer = 0;
    uint8_t playerKind = 0;
    bool nativeVisible = false;
    float aimYaw = 0;
    uint32_t aimYawBits = 0;
    float deltaYawDeg = 0.0f;
    float maxBallDelta = 0.0f;
    float maxCamDelta = 0.0f;
    uint32_t driftFrames = 0;
    uint32_t simFlags1100 = 0;
    Vec2 aimDir{};
    float englishX = 0;
    float englishY = 0;
    Vec3 tableOrigin{};
    uint32_t nativeSampleCount = 0;
    int32_t nativeEndpointIdx = -1;
    bool hasNativeDir = false;
    Vec2 nativeDir{};
    Vec3 nativeEndpointLocal{};
    float view[16]{};
    float proj[16]{};
    float viewProj[16]{};
};

bool InstallGameHooks();
void RemoveGameHooks();
bool GetLatestSnapshot(PoolFrameSnapshot& out, uint64_t maxAgeMs = 120);
bool WorldToScreen(const float vp[16], Vec3 worldPos, float screenW, float screenH,
                   float& outX, float& outY);
bool ProjectSegmentClipped(const float vp[16], Vec3 a, Vec3 b, float screenW, float screenH,
                           ScreenPoint& outA, ScreenPoint& outB);

} // namespace kpt
