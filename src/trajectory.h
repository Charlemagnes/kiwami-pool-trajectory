#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace kpt {
constexpr float kBallRadius = 0.029f;
constexpr float kBallDiameter = 0.058f;
constexpr float kFeltY = 0.740f;
constexpr float kBallCenterY = 0.769f;

struct Vec2 {
    float x = 0.0f;
    float z = 0.0f;
};

struct BallState {
    Vec2 pos{};
    float y = kBallCenterY;
    uint8_t number = 0;
    bool active = false;
};

struct RailSegment {
    Vec2 a{};
    Vec2 b{};
};

struct PocketDef {
    Vec2 center{};
    Vec2 mouth{};
    float radius = 0.0f;
};

struct TrajectoryConfig {
    int maxCueBounces = 1;
    int maxObjectBounces = 2;
    int maxComboDepth = 3;
    int maxCueDeflectBounces = 2;
    float maxCueDeflectLength = 3.5f;
    bool showCuePath = true;
    bool showCueDeflection = true;
    bool showCueCarom = true;
    bool showGhostBalls = true;
    bool highlightPockets = true;
    bool showObjectDeflection = true;
};

enum class SegmentKind {
    CueInitial,
    CueBank,
    ObjectBall,
    ObjectDeflection,
    ComboBall,
    CueDeflection,
    CueScratch,
    CaromCueHit
};

struct TrajectorySegment {
    Vec2 start{};
    Vec2 end{};
    SegmentKind kind = SegmentKind::ObjectBall;
    int depth = 0;
    bool leadsToPocket = false;
    int ballNumber = 0;
};

struct GhostBallMarker {
    Vec2 pos{};
    float radius = kBallRadius;
    int depth = 0;
    bool leadsToPocket = false;
    int hitBallNumber = 0;
};

struct PocketHighlight {
    int pocketIndex = -1;
    Vec2 center{};
    float radius = 0.0f;
    bool isScratch = false;
};

struct TrajectoryResult {
    std::vector<TrajectorySegment> segments;
    std::vector<GhostBallMarker> ghostBalls;
    std::vector<PocketHighlight> pocketHighlights;
    bool anyObjectPocketed = false;
    bool cueScratchWarning = false;
};

std::vector<RailSegment> GetTableRails(uint8_t rules);
std::vector<PocketDef> GetTablePockets(uint8_t rules);
bool SweepCircleVsCircle(Vec2 origin, Vec2 dir, Vec2 targetCenter, float combinedRadius,
                         float &outT);
bool SweepCircleVsCapsuleSegment(Vec2 origin, Vec2 dir, Vec2 segA, Vec2 segB, float radius,
                                 float &outT, Vec2 &outNormal);
bool SweepRayVsPocket(Vec2 origin, Vec2 dir, Vec2 pocketCenter, float pocketRadius, float &outT);
TrajectoryResult ComputeTrajectory(const std::array<BallState, 16> &balls, uint32_t cueIdx,
                                   Vec2 aimDir, uint8_t rules, const TrajectoryConfig &cfg);
} // namespace kpt
