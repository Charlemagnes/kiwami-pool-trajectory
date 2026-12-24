#include "../src/trajectory.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <iostream>

namespace {

using namespace kpt;

constexpr Vec2 kCorner2{1.304f, -0.657f};
constexpr Vec2 kCorner5{1.304f, 0.657f};
constexpr float kCushionZ = 0.6420308f - kBallRadius;
constexpr Vec2 kCutAim{0.8660254f, 0.5f};
constexpr Vec2 kCutCue{-0.4330127f, -0.25f};

int failures = 0;

void Check(bool condition, const char *message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        ++failures;
    }
}

Vec2 operator+(Vec2 a, Vec2 b) {
    return {a.x + b.x, a.z + b.z};
}

Vec2 operator-(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.z - b.z};
}

Vec2 operator*(Vec2 a, float scale) {
    return {a.x * scale, a.z * scale};
}

float Dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.z * b.z;
}

Vec2 Unit(Vec2 v) {
    return v * (1.0f / std::hypot(v.x, v.z));
}

bool Near(Vec2 a, Vec2 b, float tolerance = 1e-4f) {
    return std::hypot(a.x - b.x, a.z - b.z) <= tolerance;
}

Vec2 Direction(const TrajectorySegment &segment) {
    return Unit(segment.end - segment.start);
}

TrajectoryResult Trace(std::initializer_list<Vec2> positions, Vec2 aim, uint8_t rules = 0,
                       TrajectoryConfig config = {}) {
    std::array<BallState, 16> balls{};
    uint8_t index = 0;
    for (Vec2 position : positions) {
        balls[index] = {position, kBallCenterY, index, true};
        ++index;
    }
    return ComputeTrajectory(balls, 0, aim, rules, config);
}

std::vector<TrajectorySegment> Legs(const TrajectoryResult &result, SegmentKind kind) {
    std::vector<TrajectorySegment> legs;
    for (const auto &segment : result.segments) {
        if (segment.kind == kind) {
            legs.push_back(segment);
        }
    }
    return legs;
}

bool Highlighted(const TrajectoryResult &result, int index, bool scratch = false) {
    return std::any_of(result.pocketHighlights.begin(), result.pocketHighlights.end(),
                       [=](const PocketHighlight &pocket) {
                           return pocket.pocketIndex == index && pocket.isScratch == scratch;
                       });
}

void TestSweeps() {
    float t = 0;
    Vec2 normal;
    Check(SweepCircleVsCircle({0, 0}, {2, 0}, {1, 0}, 0.1f, t) && std::abs(t - 0.45f) < 1e-4f,
          "circle sweep supports non-unit directions");
    Check(SweepCircleVsCircle({-kBallDiameter, 0}, {1, 0}, {}, kBallDiameter, t) && t >= 0 &&
              t <= 1e-4f,
          "touching circles collide immediately");
    Check(SweepCircleVsCircle({-0.057f, 0}, {1, 0}, {}, kBallDiameter, t) && t >= 0 && t <= 1e-4f,
          "overlapping circles use entry contact");
    Check(!SweepCircleVsCircle({-0.057f, 0}, {-1, 0}, {}, kBallDiameter, t),
          "separating circles do not collide");
    Check(!SweepCircleVsCircle({0, 0}, {}, {1, 0}, 0.1f, t), "zero direction misses");

    Check(SweepCircleVsCapsuleSegment({0, 0}, {1, 0}, {1, -1}, {1, 1}, 0.1f, t, normal) &&
              std::abs(t - 0.9f) < 1e-4f && Near(normal, {-1, 0}),
          "capsule face time and normal");
    Check(SweepCircleVsCapsuleSegment({0, 1.09999f}, {1, 0}, {1, -1}, {1, 1}, 0.1f, t, normal) &&
              t < 1 && normal.x < 0 && normal.z > 0.999f,
          "near-grazing capsule endpoint uses the rounded normal");
    Check(!SweepCircleVsCapsuleSegment({0, 1.10001f}, {1, 0}, {1, -1}, {1, 1}, 0.1f, t, normal),
          "capsule near miss");

    Check(SweepRayVsPocket({0, 0.09999f}, {1, 0}, {1, 0}, 0.1f, t) && t < 1,
          "near-grazing pocket entry");
    Check(!SweepRayVsPocket({0, 0.10001f}, {1, 0}, {1, 0}, 0.1f, t), "pocket near miss");
    Check(SweepRayVsPocket({0.95f, 0}, {1, 0}, {1, 0}, 0.1f, t) && t <= 1e-4f,
          "pocket sweep starts inside the capture radius");

    const auto escapeZ = Trace({{0.075f, 0.668f}}, {0, 1});
    Check(escapeZ.cueScratchWarning && Highlighted(escapeZ, 4, true) && !escapeZ.segments.empty() &&
              Near(escapeZ.segments.back().end, {0.075f, 0.67f}),
          "side mouth escape clamps to the nearest pocket");
    const auto escapeX = Trace({{1.316f, 0.582f}}, {1, 0});
    Check(escapeX.cueScratchWarning && Highlighted(escapeX, 5, true) && !escapeX.segments.empty() &&
              Near(escapeX.segments.back().end, {1.32f, 0.582f}),
          "corner mouth escape clamps to the nearest pocket");
}

void TestStraightAndCut() {
    const Vec2 target{0.7f, -0.3f};
    const Vec2 aim = Unit(kCorner2 - target);
    const auto straight = Trace({target - aim * 0.5f, target}, aim);
    Check(straight.anyObjectPocketed && Highlighted(straight, 2),
          "straight shot pockets in corner 2");
    Check(straight.ghostBalls.size() == 1 &&
              Near(straight.ghostBalls.front().pos, target - aim * kBallDiameter) &&
              straight.ghostBalls.front().leadsToPocket,
          "straight shot primary ghost position and pocket flag");

    const Vec2 cutTarget{0.5f + kBallDiameter, 0};
    const auto cut = Trace({kCutCue + Vec2{0.5f, 0}, cutTarget}, kCutAim);
    const auto object = Legs(cut, SegmentKind::ObjectBall);
    const auto deflection = Legs(cut, SegmentKind::CueDeflection);
    Check(!object.empty() && !deflection.empty() && cut.ghostBalls.size() == 1,
          "30-degree cut produces both paths and a ghost");
    if (!object.empty() && !deflection.empty() && !cut.ghostBalls.empty()) {
        const Vec2 objectDirection = Direction(object.front());
        Check(Near(objectDirection, Unit(cutTarget - cut.ghostBalls.front().pos)) &&
                  Near(objectDirection, {1, 0}),
              "30-degree cut follows the line of centers");
        Check(std::abs(Dot(objectDirection, Direction(deflection.front()))) < 1e-3f,
              "30-degree cut deflection is perpendicular");
    }
}

void TestBanksAndJaw() {
    for (int bounces : {1, 2}) {
        const Vec2 target = bounces == 1 ? Vec2{0.3f, 0.0f} : Vec2{-0.6f, -0.2f};
        const Vec2 pocket = bounces == 1 ? kCorner2 : kCorner5;
        // Mirror the destination across the cushion lines to get the incident direction.
        const Vec2 unfolded{pocket.x, bounces * 2 * kCushionZ + std::abs(pocket.z)};
        const Vec2 aim = Unit(unfolded - target);
        const auto result = Trace({target - aim * 0.3f, target}, aim);
        const auto object = Legs(result, SegmentKind::ObjectBall);
        Check(result.anyObjectPocketed && Highlighted(result, bounces == 1 ? 2 : 5) &&
                  object.size() == static_cast<size_t>(bounces + 1),
              bounces == 1 ? "single bank into corner 2" : "double bank into corner 5");
        for (int i = 0; i < bounces && i + 1 < static_cast<int>(object.size()); ++i) {
            const float cushion = i == 0 ? kCushionZ : -kCushionZ;
            Check(std::abs(object[i].end.z - cushion) < 1e-4f, "bank touches the expected cushion");
        }
    }

    constexpr Vec2 jaw{0.080f, 0.6420308f};
    constexpr Vec2 aim{0, 1};
    const auto result = Trace({{0.06f, 0.4f}}, aim);
    const auto incoming = Legs(result, SegmentKind::CueInitial);
    const auto outgoing = Legs(result, SegmentKind::CueBank);
    Check(incoming.size() == 1 && outgoing.size() == 1, "jaw graze produces a cushion bounce");
    if (incoming.size() == 1 && outgoing.size() == 1) {
        const Vec2 offset = incoming.front().end - jaw;
        const Vec2 normal = Unit(offset);
        Check(std::abs(std::hypot(offset.x, offset.z) - kBallRadius) < 1e-4f && normal.x < -0.5f &&
                  Near(Direction(outgoing.front()), aim - normal * (2 * Dot(aim, normal))),
              "jaw bounce reflects around the knuckle normal");
    }
}

void TestCombinations() {
    // The first two objects in the three-ball combination start slightly overlapped.
    const auto two = Trace({{0, -0.1f}, {0, -0.3f}, {0, -0.5f}}, {0, -1});
    const auto three = Trace({{0, -0.1f}, {0, -0.3f}, {0, -0.3579f}, {0, -0.5f}}, {0, -1});
    for (const auto *result : {&two, &three}) {
        const int count = result == &two ? 2 : 3;
        const auto primary = Legs(*result, SegmentKind::ObjectBall);
        Check(result->anyObjectPocketed && Highlighted(*result, 1) && primary.size() == 1 &&
                  primary.front().depth == 0 && primary.front().leadsToPocket,
              "combination marks the primary object leg");
        if (count == 3 && primary.size() == 1) {
            Check(Near(primary.front().start, primary.front().end, 1.01e-4f),
                  "overlapping combination transfers immediately");
        }
        const auto combo = Legs(*result, SegmentKind::ComboBall);
        Check(combo.size() == static_cast<size_t>(count - 1), "combination leg count");
        for (size_t i = 0; i < combo.size(); ++i) {
            Check(combo[i].leadsToPocket && combo[i].depth == static_cast<int>(i + 1),
                  "combination leg depth and pocket flag");
        }
        Check(result->ghostBalls.size() == static_cast<size_t>(count), "combination ghost count");
        for (size_t i = 0; i < result->ghostBalls.size(); ++i) {
            const auto &ghost = result->ghostBalls[i];
            Check(ghost.leadsToPocket && ghost.depth == static_cast<int>(i) &&
                      ghost.hitBallNumber == static_cast<int>(i + 1),
                  "combination marks every ghost, including the primary");
        }
    }
}

constexpr Vec2 kComboDirection{0.8660254f, -0.5f};

TrajectoryResult TraceObjectCut(Vec2 contact, uint8_t rules, TrajectoryConfig config = {}) {
    return Trace({contact - Vec2{0.7f, 0}, contact - Vec2{0.25f, 0},
                  contact + kComboDirection * kBallDiameter},
                 {1, 0}, rules, config);
}

void TestObjectDeflectionBounce() {
    const auto result = TraceObjectCut({0.3f, 0}, 3);
    const auto deflection = Legs(result, SegmentKind::ObjectDeflection);
    const auto combo = Legs(result, SegmentKind::ComboBall);
    Check(deflection.size() >= 2 && !combo.empty(),
          "30-degree object cut produces both paths and a bounce");
    if (deflection.size() >= 2 && !combo.empty()) {
        Check(std::abs(Dot(Direction(deflection.front()), Direction(combo.front()))) < 1e-3f,
              "object deflection is perpendicular to the combo");
        Check(std::abs(deflection.front().end.z - kCushionZ) < 1e-4f &&
                  Direction(deflection[1]).z < 0,
              "object deflection reflects off the top cushion");
    }

    TrajectoryConfig config;
    config.showObjectDeflection = false;
    const auto hidden = TraceObjectCut({0.3f, 0}, 3, config);
    Check(Legs(hidden, SegmentKind::ObjectDeflection).empty() &&
              !Legs(hidden, SegmentKind::ComboBall).empty(),
          "disabling object deflection preserves the combo path");
}

void TestObjectDeflectionPocketFlags(Vec2 contact, bool comboPocketed, int pocketIndex) {
    TrajectoryConfig config;
    config.maxObjectBounces = 0;
    const auto result = TraceObjectCut(contact, 0, config);
    Check(result.anyObjectPocketed && result.pocketHighlights.size() == 1 &&
              Highlighted(result, pocketIndex),
          "only the expected object pocket is highlighted");
    for (const auto kind : {SegmentKind::ObjectBall, SegmentKind::ComboBall,
                            SegmentKind::ObjectDeflection}) {
        const auto legs = Legs(result, kind);
        const bool expected = kind == SegmentKind::ObjectBall ||
                              (kind == SegmentKind::ComboBall ? comboPocketed : !comboPocketed);
        Check(!legs.empty() && std::all_of(legs.begin(), legs.end(), [=](const auto &leg) {
                  return leg.leadsToPocket == expected;
              }),
              "pocket flag follows the incoming path and only the successful branch");
    }
    Check(result.ghostBalls.size() == 2 && result.ghostBalls[0].leadsToPocket &&
              result.ghostBalls[1].leadsToPocket == comboPocketed,
          "secondary ghost is marked only if the struck combo ball pockets");
}

void TestObjectDeflectionCaromPocket() {
    const Vec2 deflectionDirection{0.5f, 0.8660254f};
    const Vec2 sidePocket{0, 0.708f};
    TestObjectDeflectionPocketFlags(sidePocket - deflectionDirection * 0.8f, false, 4);
}

void TestObjectDeflectionComboPocket() {
    TestObjectDeflectionPocketFlags(kCorner2 - kComboDirection * 0.8f, true, 2);
}

void TestHeadOnObjectCombination() {
    const auto result = Trace({{-0.7f, 0}, {-0.25f, 0}, {0.3f, 0}}, {1, 0}, 3);
    Check(!Legs(result, SegmentKind::ComboBall).empty() &&
              Legs(result, SegmentKind::ObjectDeflection).empty(),
          "head-on object combination has no deflection");
}

void TestKickAndScratches() {
    const Vec2 outgoing{0.8f, -0.6f};
    const Vec2 incoming{0.8f, 0.6f};
    const Vec2 target = kCorner2 - outgoing * 0.65f;
    const Vec2 ghost = target - outgoing * kBallDiameter;
    const Vec2 bounce = ghost - outgoing * ((kCushionZ - ghost.z) / -outgoing.z);
    const auto kick = Trace({bounce - incoming * 0.35f, target}, incoming);
    const auto initial = Legs(kick, SegmentKind::CueInitial);
    const auto bank = Legs(kick, SegmentKind::CueBank);
    Check(kick.anyObjectPocketed && Highlighted(kick, 2) && initial.size() == 1 &&
              bank.size() == 1 && Near(initial.front().end, bounce) &&
              Near(bank.front().end, ghost, 3e-4f) && !initial.front().leadsToPocket &&
              !bank.front().leadsToPocket,
          "one-cushion kick pockets the object and keeps cue flags clear");

    const auto direct = Trace({{0, 0}}, {0, 1});
    Check(direct.cueScratchWarning && Highlighted(direct, 4, true) &&
              Legs(direct, SegmentKind::CueScratch).size() == 1,
          "direct scratch warns and highlights the side pocket");

    const auto deflected = Trace({kCutCue, {kBallDiameter, 0}}, kCutAim);
    Check(deflected.cueScratchWarning && Highlighted(deflected, 4, true) &&
              Legs(deflected, SegmentKind::CueInitial).size() == 1 &&
              Legs(deflected, SegmentKind::CueScratch).size() == 1 &&
              Legs(deflected, SegmentKind::CueDeflection).empty(),
          "post-impact scratch marks the cue deflection");
}

void TestCarom() {
    Check(GetTableRails(3).size() == 4 && GetTablePockets(3).empty(), "Four-Ball geometry");
    for (Vec2 aim : {Vec2{0, 1}, Vec2{0, -1}, kCorner2, kCorner5, Vec2{-kCorner2.x, kCorner2.z},
                     Vec2{-kCorner5.x, kCorner5.z}}) {
        const auto closed = Trace({{0, 0}}, aim, 3);
        Check(Legs(closed, SegmentKind::CueBank).size() == 1 && !closed.cueScratchWarning &&
                  closed.pocketHighlights.empty(),
              "Four-Ball cushions close every pocket opening");
    }

    TrajectoryConfig config;
    config.maxCueDeflectLength = 2.0f;
    for (const bool bank : {false, true}) {
        const Vec2 second{0, bank ? -0.25f : 0.4f};
        const auto result = Trace({kCutCue, {kBallDiameter, 0}, second}, kCutAim, 3, config);
        const auto carom = Legs(result, SegmentKind::CaromCueHit);
        Check(carom.size() == (bank ? 2u : 1u) &&
                  Legs(result, SegmentKind::CueDeflection).empty() && !result.cueScratchWarning,
              bank ? "rail carom marks both deflection legs" : "direct carom marks the deflection");
        if (!carom.empty()) {
            Check(
                std::abs(std::hypot(carom.back().end.x - second.x, carom.back().end.z - second.z) -
                         kBallDiameter) < 1e-4f,
                "carom ends at contact with the second object");
            if (bank) {
                Check(std::abs(carom.front().end.z - kCushionZ) < 1e-4f,
                      "carom banks off the cushion");
            }
        }
    }
}

void TestPocketCaromDirectPocket() {
    const auto result = Trace({kCutCue, {kBallDiameter, 0}, {0, 0.35f}}, kCutAim, 0);
    Check(result.anyObjectPocketed && !result.cueScratchWarning && Highlighted(result, 4, false),
          "direct pocket carom pockets ball A in side pocket 4");
    const auto deflection = Legs(result, SegmentKind::CueDeflection);
    Check(deflection.size() == 1 && deflection.front().leadsToPocket,
          "direct pocket carom marks cue deflection leg");
    const auto combo = Legs(result, SegmentKind::ComboBall);
    Check(combo.size() == 1 && combo.front().ballNumber == 2 && combo.front().leadsToPocket &&
              Near(Direction(combo.front()), {0, 1}),
          "direct pocket carom traces ball A along +Z to pocket");
    const auto primary = Legs(result, SegmentKind::ObjectBall);
    Check(std::all_of(primary.begin(), primary.end(),
                      [](const auto &leg) { return !leg.leadsToPocket; }),
          "direct pocket carom leaves primary object ball unmarked");
    Check(result.ghostBalls.size() == 2 && result.ghostBalls[0].leadsToPocket &&
              result.ghostBalls[1].leadsToPocket && result.ghostBalls[1].hitBallNumber == 2 &&
              Near(result.ghostBalls[1].pos, {0, 0.35f - kBallDiameter}),
          "direct pocket carom marks both ghosts with ball A contact position");
}

void TestPocketCaromBankAndNonPocket() {
    const Vec2 cue = kCutCue + Vec2{0.5f, 0};
    const Vec2 obj{0.5f + kBallDiameter, 0};

    {
        const Vec2 e{0.5f, -0.2f};
        const Vec2 caromDir = Unit(kCorner2 - e);
        const Vec2 a = e + caromDir * kBallDiameter;
        const auto result = Trace({cue, obj, a}, kCutAim, 0);
        Check(result.anyObjectPocketed && Highlighted(result, 2, false),
              "banked pocket carom pockets ball A in corner 2");
        const auto deflection = Legs(result, SegmentKind::CueDeflection);
        Check(deflection.size() == 2 &&
                  std::all_of(deflection.begin(), deflection.end(),
                              [](const auto &leg) { return leg.leadsToPocket; }),
              "banked pocket carom marks both cue deflection legs");
        const auto combo = Legs(result, SegmentKind::ComboBall);
        Check(!combo.empty() && std::all_of(combo.begin(), combo.end(),
                                            [](const auto &leg) { return leg.leadsToPocket; }),
              "banked pocket carom marks combo ball legs");
        const auto primary = Legs(result, SegmentKind::ObjectBall);
        Check(std::all_of(primary.begin(), primary.end(),
                          [](const auto &leg) { return !leg.leadsToPocket; }),
              "banked pocket carom leaves primary object ball unmarked");
        Check(result.ghostBalls.size() == 2 && result.ghostBalls[0].leadsToPocket &&
                  result.ghostBalls[1].leadsToPocket,
              "banked pocket carom marks both ghosts");
    }

    {
        TrajectoryConfig config;
        config.maxObjectBounces = 0;
        const auto result = Trace({cue, obj, {0.5f, -0.2f}}, kCutAim, 0, config);
        Check(!result.anyObjectPocketed && result.pocketHighlights.empty(),
              "non-pocketed carom highlights no pockets");
        const auto deflection = Legs(result, SegmentKind::CueDeflection);
        Check(deflection.size() == 2 &&
                  std::all_of(deflection.begin(), deflection.end(),
                              [](const auto &leg) { return !leg.leadsToPocket; }),
              "non-pocketed carom leaves both cue deflection legs unmarked");
        const auto combo = Legs(result, SegmentKind::ComboBall);
        Check(combo.size() == 1 && !combo.front().leadsToPocket,
              "non-pocketed carom leaves single combo leg unmarked");
        Check(result.ghostBalls.size() == 2 && !result.ghostBalls[0].leadsToPocket &&
                  !result.ghostBalls[1].leadsToPocket,
              "non-pocketed carom leaves both ghosts unmarked");
    }
}

void TestShowCueCaromDisabled() {
    TrajectoryConfig config;
    config.showCueCarom = false;
    const auto result = Trace({kCutCue, {kBallDiameter, 0}, {0, 0.35f}}, kCutAim, 0, config);
    Check(!result.anyObjectPocketed, "disabled cue carom does not pocket ball A");
    const auto deflection = Legs(result, SegmentKind::CueDeflection);
    Check(deflection.size() == 1 && !deflection.front().leadsToPocket,
          "disabled cue carom leaves cue deflection unmarked");
    Check(Legs(result, SegmentKind::ComboBall).empty(), "disabled cue carom produces no combo legs");
    Check(result.ghostBalls.size() == 1, "disabled cue carom emits only primary ghost");
}

} // namespace

int main() {
    TestSweeps();
    TestStraightAndCut();
    TestBanksAndJaw();
    TestCombinations();
    TestObjectDeflectionBounce();
    TestObjectDeflectionCaromPocket();
    TestObjectDeflectionComboPocket();
    TestHeadOnObjectCombination();
    TestKickAndScratches();
    TestCarom();
    TestPocketCaromDirectPocket();
    TestPocketCaromBankAndNonPocket();
    TestShowCueCaromDisabled();
    if (failures == 0) {
        std::cout << "All trajectory tests passed.\n";
    }
    return failures == 0 ? 0 : 1;
}
