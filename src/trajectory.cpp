#include "trajectory.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace kpt {
namespace {
struct DVec2 {
    double x = 0.0;
    double z = 0.0;
};

DVec2 toDVec(Vec2 v) {
    return {v.x, v.z};
}
Vec2 toVec2(DVec2 v) {
    return {static_cast<float>(v.x), static_cast<float>(v.z)};
}
DVec2 operator+(DVec2 a, DVec2 b) {
    return {a.x + b.x, a.z + b.z};
}
DVec2 operator-(DVec2 a, DVec2 b) {
    return {a.x - b.x, a.z - b.z};
}
DVec2 operator*(DVec2 a, double s) {
    return {a.x * s, a.z * s};
}
double dot(DVec2 a, DVec2 b) {
    return a.x * b.x + a.z * b.z;
}
double len(DVec2 a) {
    return std::sqrt(dot(a, a));
}
DVec2 norm(DVec2 a) {
    double l = len(a);
    return l > 1e-8 ? a * (1 / l) : DVec2{};
}
constexpr double eps = 1e-4;
} // namespace

std::vector<RailSegment> GetTableRails(uint8_t rules) {
    constexpr float x = 1.2930982f, z = .6420308f;
    if (rules == 3) {
        return {{{x, -z}, {x, z}}, {{-x, -z}, {-x, z}}, {{-x, z}, {x, z}}, {{-x, -z}, {x, -z}}};
    }
    return {{{x, -.5538f}, {x, .5538f}}, {{-x, -.5538f}, {-x, .5538f}},
            {{.08f, z}, {1.1908f, z}},   {{-1.1908f, z}, {-.08f, z}},
            {{.08f, -z}, {1.1908f, -z}}, {{-1.1908f, -z}, {-.08f, -z}}};
}

std::vector<PocketDef> GetTablePockets(uint8_t r) {
    if (r == 3) {
        return {};
    }
    return {{{-1.304f, -.657f}, {-1.279f, -.632f}, .0732f},
            {{0, -.708f}, {0, -.6885f}, .07f},
            {{1.304f, -.657f}, {1.279f, -.632f}, .0732f},
            {{-1.304f, .657f}, {-1.279f, .632f}, .0732f},
            {{0, .708f}, {0, .6885f}, .07f},
            {{1.304f, .657f}, {1.279f, .632f}, .0732f}};
}

namespace {
bool sweepCircle(DVec2 o, DVec2 d, DVec2 c, double r, double &t) {
    const double x = o.x - c.x;
    const double z = o.z - c.z;
    const double dx = d.x;
    const double dz = d.z;
    const double radiusSquared = r * r;
    const double approach = x * dx + z * dz;
    if (approach >= 0) {
        return false;
    }
    const double separation = x * x + z * z - radiusSquared;
    if (separation <= 0) {
        t = eps;
        return true;
    }
    const double cross = x * dz - z * dx;
    const double discriminant = (dx * dx + dz * dz) * radiusSquared - cross * cross;
    if (discriminant < 0) {
        return false;
    }
    // Equivalent to the entry root, without cancellation near contact.
    t = separation / (-approach + std::sqrt(discriminant));
    return true;
}

bool sweepCapsule(DVec2 o, DVec2 d, DVec2 a, DVec2 b, double r, double &t, DVec2 &n) {
    double best = std::numeric_limits<double>::infinity();
    DVec2 edge = b - a;
    double l = len(edge);
    if (l > 1e-8) {
        DVec2 u = edge * (1 / l), p = {-u.z, u.x};
        for (double sign : {-1.0, 1.0}) {
            DVec2 normal = p * sign;
            double den = dot(d, normal);
            if (den >= 0.0) {
                continue;
            }
            const double distance = dot(o - a, normal);
            if (distance < 0.0) {
                continue;
            }
            const double v = distance <= r ? eps : (r - distance) / den;
            double proj = dot(o + d * v - a, u);
            if (proj >= 0 && proj <= l && v < best) {
                best = v;
                n = normal;
            }
        }
    }
    for (DVec2 c : {a, b}) {
        double v;
        if (sweepCircle(o, d, c, r, v) && v < best) {
            DVec2 normal = norm(dot(o - c, o - c) <= r * r ? o - c : o + d * v - c);
            if (dot(d, normal) < 0.0) {
                best = v;
                n = normal;
            }
        }
    }
    if (!std::isfinite(best)) {
        return false;
    }
    t = best;
    return true;
}

} // namespace

bool SweepCircleVsCircle(Vec2 o, Vec2 d, Vec2 c, float r, float &t) {
    double hitTime;
    if (!sweepCircle(toDVec(o), toDVec(d), toDVec(c), r, hitTime)) {
        return false;
    }
    t = static_cast<float>(hitTime);
    return true;
}

bool SweepCircleVsCapsuleSegment(Vec2 o, Vec2 d, Vec2 a, Vec2 b, float r, float &t, Vec2 &n) {
    double hitTime;
    DVec2 normal;
    if (!sweepCapsule(toDVec(o), toDVec(d), toDVec(a), toDVec(b), r, hitTime, normal)) {
        return false;
    }
    t = static_cast<float>(hitTime);
    n = toVec2(normal);
    return true;
}

bool SweepRayVsPocket(Vec2 o, Vec2 d, Vec2 c, float r, float &t) {
    return SweepCircleVsCircle(o, d, c, r, t);
}

TrajectoryResult ComputeTrajectory(const std::array<BallState, 16> &balls, uint32_t cue, Vec2 aim,
                                   uint8_t rules, const TrajectoryConfig &cfg) {
    TrajectoryResult result;
    if (cue >= 16 || !balls[cue].active || len(toDVec(aim)) < 1e-5) {
        return result;
    }
    auto rails = GetTableRails(rules);
    auto pockets = GetTablePockets(rules);
    enum class HitType { None, Ball, Rail, Pocket };
    struct Hit {
        double t = 4.0;
        HitType type = HitType::None;
        int index = -1;
        DVec2 normal{};
    };
    auto find = [&](DVec2 o, DVec2 d, uint32_t mask, double limit) {
        Hit h;
        h.t = limit;
        double t;
        DVec2 n;
        for (int i = 0; i < 16; i++) {
            if (balls[i].active && !(mask & (1u << i)) &&
                sweepCircle(o, d, toDVec(balls[i].pos), kBallDiameter, t) && t < h.t) {
                h = {t, HitType::Ball, i, {}};
            }
        }
        for (auto rail : rails) {
            if (sweepCapsule(o, d, toDVec(rail.a), toDVec(rail.b), kBallRadius, t, n) && t < h.t) {
                h = {t, HitType::Rail, -1, n};
            }
        }
        for (int i = 0; i < (int)pockets.size(); i++) {
            if (sweepCircle(o, d, toDVec(pockets[i].center), pockets[i].radius, t) && t < h.t) {
                h = {t, HitType::Pocket, i, {}};
            }
        }
        // A ball that clears the mouth without a circle hit still leaves the table.
        if (!pockets.empty()) {
            double v = std::numeric_limits<double>::infinity();
            for (int axis = 0; axis < 2; axis++) {
                double coord = axis ? o.z : o.x, dir = axis ? d.z : d.x, bound = axis ? .67 : 1.32;
                if (std::abs(coord) > bound) {
                    v = 0.0;
                } else if (std::abs(dir) > 1e-8) {
                    double q = ((dir > 0 ? bound : -bound) - coord) / dir;
                    if (q >= 0.0) {
                        v = std::min(v, q);
                    }
                }
            }
            if (v < h.t) {
                DVec2 p = o + d * v;
                int idx = 0;
                for (int i = 1; i < (int)pockets.size(); i++) {
                    if (len(p - toDVec(pockets[i].center)) < len(p - toDVec(pockets[idx].center))) {
                        idx = i;
                    }
                }
                h = {v, HitType::Pocket, idx, {}};
            }
        }
        return h;
    };
    auto highlight = [&](int i, bool scratch) {
        if (cfg.highlightPockets && i >= 0) {
            result.pocketHighlights.push_back({i, pockets[i].center, pockets[i].radius, scratch});
        }
    };
    auto object = [&](auto &&self, int idx, DVec2 o, DVec2 d, int depth, uint32_t mask) -> bool {
        size_t segStart = result.segments.size(), ghostStart = result.ghostBalls.size();
        mask |= 1u << idx;
        for (int bounce = 0; bounce < 64; bounce++) {
            Hit h = find(o, d, mask, 4);
            DVec2 end = o + d * h.t;
            result.segments.push_back({toVec2(o), toVec2(end),
                                       depth ? SegmentKind::ComboBall : SegmentKind::ObjectBall,
                                       depth, false, balls[idx].number});
            if (h.type == HitType::Ball) {
                const size_t incomingEnd = result.segments.size();
                const DVec2 next = norm(toDVec(balls[h.index].pos) - end);
                bool comboPocketed = false;
                if (depth + 1 < cfg.maxComboDepth) {
                    const size_t secondaryGhostIdx = result.ghostBalls.size();
                    if (cfg.showGhostBalls) {
                        result.ghostBalls.push_back(
                            {toVec2(end), kBallRadius, depth + 1, false, balls[h.index].number});
                    }
                    comboPocketed =
                        self(self, h.index, toDVec(balls[h.index].pos), next, depth + 1, mask);
                    if (comboPocketed && cfg.showGhostBalls) {
                        result.ghostBalls[secondaryGhostIdx].leadsToPocket = true;
                    }
                }

                bool deflectPocketed = false;
                if (cfg.showObjectDeflection && depth == 0) {
                    const DVec2 objDeflect = d - next * dot(d, next);
                    if (len(objDeflect) > 0.02) {
                        DVec2 defDir = norm(objDeflect);
                        DVec2 defOrigin = end + defDir * eps;
                        const uint32_t defMask = mask | (1u << h.index);
                        const size_t defStart = result.segments.size();
                        for (int db = 0; db < 64; ++db) {
                            const Hit h2 = find(defOrigin, defDir, defMask, 4);
                            const DVec2 defEnd = defOrigin + defDir * h2.t;
                            result.segments.push_back(
                                {toVec2(defOrigin), toVec2(defEnd), SegmentKind::ObjectDeflection,
                                 0, false, balls[idx].number});
                            if (h2.type == HitType::Pocket) {
                                deflectPocketed = true;
                                result.anyObjectPocketed = true;
                                highlight(h2.index, false);
                                for (size_t i = defStart; i < result.segments.size(); ++i) {
                                    result.segments[i].leadsToPocket = true;
                                }
                                break;
                            }
                            if (h2.type != HitType::Rail || db >= cfg.maxObjectBounces) {
                                break;
                            }
                            defDir = norm(defDir - h2.normal * (2 * dot(defDir, h2.normal)));
                            defOrigin = defEnd + h2.normal * eps;
                        }
                    }
                }

                if (comboPocketed || deflectPocketed) {
                    for (size_t i = segStart; i < incomingEnd; ++i) {
                        result.segments[i].leadsToPocket = true;
                    }
                    return true;
                }
                break;
            }
            if (h.type == HitType::Pocket) {
                result.anyObjectPocketed = true;
                highlight(h.index, false);
                for (size_t i = segStart; i < result.segments.size(); i++) {
                    result.segments[i].leadsToPocket = true;
                }
                for (size_t i = ghostStart; i < result.ghostBalls.size(); i++) {
                    result.ghostBalls[i].leadsToPocket = true;
                }
                return true;
            }
            if (h.type != HitType::Rail || bounce >= cfg.maxObjectBounces) {
                break;
            }
            d = norm(d - h.normal * (2 * dot(d, h.normal)));
            o = end + h.normal * eps;
        }
        return false;
    };
    DVec2 o = toDVec(balls[cue].pos), d = norm(toDVec(aim));
    for (int bounce = 0; bounce < 64; bounce++) {
        Hit h = find(o, d, 1u << cue, 4);
        DVec2 end = o + d * h.t;
        SegmentKind kind = bounce ? SegmentKind::CueBank : SegmentKind::CueInitial;
        if (h.type == HitType::Pocket) {
            kind = SegmentKind::CueScratch;
        }
        if (cfg.showCuePath || h.type == HitType::Pocket) {
            result.segments.push_back({toVec2(o), toVec2(end), kind, 0, false, balls[cue].number});
        }
        if (h.type == HitType::Pocket) {
            result.cueScratchWarning = true;
            highlight(h.index, true);
            break;
        }
        if (h.type == HitType::Ball) {
            size_t ghost = result.ghostBalls.size();
            if (cfg.showGhostBalls) {
                result.ghostBalls.push_back({toVec2(end), kBallRadius, 0, false, balls[h.index].number});
            }
            DVec2 od = norm(toDVec(balls[h.index].pos) - end), def = d - od * dot(d, od);
            bool cueCaromPocketed = false;
            if (cfg.showCueDeflection && len(def) > .02) {
                DVec2 dd = norm(def), p = end + dd * eps;
                double remaining = std::max(0.0, static_cast<double>(cfg.maxCueDeflectLength));
                size_t begin = result.segments.size();
                for (int b = 0; b < 64 && remaining > eps; b++) {
                    Hit q = find(p, dd, (1u << cue) | (1u << h.index), remaining);
                    DVec2 e = p + dd * q.t;
                    result.segments.push_back(
                        {toVec2(p), toVec2(e), SegmentKind::CueDeflection, 0, false, balls[cue].number});
                    remaining -= q.t;
                    const bool scratch = q.type == HitType::Pocket;
                    const bool carom = q.type == HitType::Ball && rules == 3;
                    if (scratch || carom) {
                        if (scratch) {
                            result.cueScratchWarning = true;
                            highlight(q.index, true);
                        }
                        const auto kind =
                            scratch ? SegmentKind::CueScratch : SegmentKind::CaromCueHit;
                        for (size_t j = begin; j < result.segments.size(); j++) {
                            result.segments[j].kind = kind;
                        }
                        break;
                    }
                    if (q.type == HitType::Ball && rules != 3) {
                        if (cfg.showCueCarom) {
                            const size_t cueDeflectEnd = result.segments.size();
                            const DVec2 caromDir = norm(toDVec(balls[q.index].pos) - e);
                            if (len(caromDir) > 1e-5) {
                                const size_t caromGhostIdx = result.ghostBalls.size();
                                if (cfg.showGhostBalls) {
                                    result.ghostBalls.push_back(
                                        {toVec2(e), kBallRadius, 1, false, balls[q.index].number});
                                }
                                if (object(object, q.index, toDVec(balls[q.index].pos), caromDir, 1,
                                           (1u << cue) | (1u << h.index))) {
                                    cueCaromPocketed = true;
                                    if (cfg.showGhostBalls) {
                                        result.ghostBalls[caromGhostIdx].leadsToPocket = true;
                                    }
                                    for (size_t j = begin; j < cueDeflectEnd; ++j) {
                                        result.segments[j].leadsToPocket = true;
                                    }
                                }
                            }
                        }
                        break;
                    }
                    if (q.type != HitType::Rail || b >= cfg.maxCueDeflectBounces) {
                        break;
                    }
                    dd = norm(dd - q.normal * (2 * dot(dd, q.normal)));
                    p = e + q.normal * eps;
                }
            }
            const bool primaryPocketed =
                object(object, h.index, toDVec(balls[h.index].pos), od, 0, (1u << cue));
            if ((primaryPocketed || cueCaromPocketed) && cfg.showGhostBalls) {
                result.ghostBalls[ghost].leadsToPocket = true;
            }
            break;
        }
        if (h.type != HitType::Rail || bounce >= cfg.maxCueBounces) {
            break;
        }
        d = norm(d - h.normal * (2 * dot(d, h.normal)));
        o = end + h.normal * eps;
    }
    return result;
}
} // namespace kpt
