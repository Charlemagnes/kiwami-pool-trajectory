#include "trajectory.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace kpt {
namespace {
Vec2 operator+(Vec2 a, Vec2 b) {
    return {a.x + b.x, a.z + b.z};
}
Vec2 operator-(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.z - b.z};
}
Vec2 operator*(Vec2 a, float s) {
    return {a.x * s, a.z * s};
}
float dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.z * b.z;
}
float len(Vec2 a) {
    return std::sqrt(dot(a, a));
}
Vec2 norm(Vec2 a) {
    float l = len(a);
    return l > 1e-8f ? a * (1 / l) : Vec2{};
}
constexpr float eps = 1e-4f;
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

bool SweepCircleVsCircle(Vec2 o, Vec2 d, Vec2 c, float r, float &t) {
    const double x = static_cast<double>(o.x) - c.x;
    const double z = static_cast<double>(o.z) - c.z;
    const double dx = d.x;
    const double dz = d.z;
    const double radiusSquared = static_cast<double>(r) * r;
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
    t = static_cast<float>(separation / (-approach + std::sqrt(discriminant)));
    return true;
}

bool SweepCircleVsCapsuleSegment(Vec2 o, Vec2 d, Vec2 a, Vec2 b, float r, float &t, Vec2 &n) {
    float best = std::numeric_limits<float>::infinity();
    Vec2 edge = b - a;
    float l = len(edge);
    if (l > 1e-8f) {
        Vec2 u = edge * (1 / l), p = {-u.z, u.x};
        for (float sign : {-1.f, 1.f}) {
            Vec2 normal = p * sign;
            float den = dot(d, normal);
            if (den >= 0.0f) {
                continue;
            }
            const float distance = dot(o - a, normal);
            if (distance < 0.0f) {
                continue;
            }
            const float v = distance <= r ? eps : (r - distance) / den;
            float proj = dot(o + d * v - a, u);
            if (proj >= 0 && proj <= l && v < best) {
                best = v;
                n = normal;
            }
        }
    }
    for (Vec2 c : {a, b}) {
        float v;
        if (SweepCircleVsCircle(o, d, c, r, v) && v < best) {
            Vec2 normal = norm(dot(o - c, o - c) <= r * r ? o - c : o + d * v - c);
            if (dot(d, normal) < 0.0f) {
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

bool SweepRayVsPocket(Vec2 o, Vec2 d, Vec2 c, float r, float &t) {
    return SweepCircleVsCircle(o, d, c, r, t);
}

TrajectoryResult ComputeTrajectory(const std::array<BallState, 16> &balls, uint32_t cue, Vec2 aim,
                                   uint8_t rules, const TrajectoryConfig &cfg) {
    TrajectoryResult result;
    if (cue >= 16 || !balls[cue].active || len(aim) < 1e-5f) {
        return result;
    }
    aim = norm(aim);
    auto rails = GetTableRails(rules);
    auto pockets = GetTablePockets(rules);
    enum class HitType { None, Ball, Rail, Pocket };
    struct Hit {
        float t = 4.0f;
        HitType type = HitType::None;
        int index = -1;
        Vec2 normal{};
    };
    auto find = [&](Vec2 o, Vec2 d, uint32_t mask, float limit) {
        Hit h;
        h.t = limit;
        float t;
        Vec2 n;
        for (int i = 0; i < 16; i++) {
            if (balls[i].active && !(mask & (1u << i)) &&
                SweepCircleVsCircle(o, d, balls[i].pos, kBallDiameter, t) && t < h.t) {
                h = {t, HitType::Ball, i, {}};
            }
        }
        for (auto rail : rails) {
            if (SweepCircleVsCapsuleSegment(o, d, rail.a, rail.b, kBallRadius, t, n) && t < h.t) {
                h = {t, HitType::Rail, -1, n};
            }
        }
        for (int i = 0; i < (int)pockets.size(); i++) {
            if (SweepRayVsPocket(o, d, pockets[i].center, pockets[i].radius, t) && t < h.t) {
                h = {t, HitType::Pocket, i, {}};
            }
        }
        // A ball that clears the mouth without a circle hit still leaves the table.
        if (!pockets.empty()) {
            float v = std::numeric_limits<float>::infinity();
            for (int axis = 0; axis < 2; axis++) {
                float coord = axis ? o.z : o.x, dir = axis ? d.z : d.x, bound = axis ? .67f : 1.32f;
                if (std::abs(coord) > bound) {
                    v = 0.0f;
                } else if (std::abs(dir) > 1e-8f) {
                    float q = ((dir > 0 ? bound : -bound) - coord) / dir;
                    if (q >= 0.0f) {
                        v = std::min(v, q);
                    }
                }
            }
            if (v < h.t) {
                Vec2 p = o + d * v;
                int idx = 0;
                for (int i = 1; i < (int)pockets.size(); i++) {
                    if (len(p - pockets[i].center) < len(p - pockets[idx].center)) {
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
    auto object = [&](auto &&self, int idx, Vec2 o, Vec2 d, int depth, uint32_t mask) -> bool {
        size_t segStart = result.segments.size(), ghostStart = result.ghostBalls.size();
        mask |= 1u << idx;
        for (int bounce = 0; bounce < 64; bounce++) {
            Hit h = find(o, d, mask, 4);
            Vec2 end = o + d * h.t;
            result.segments.push_back({o, end,
                                       depth ? SegmentKind::ComboBall : SegmentKind::ObjectBall,
                                       depth, false, balls[idx].number});
            bool pocket = false;
            if (h.type == HitType::Pocket) {
                result.anyObjectPocketed = true;
                highlight(h.index, false);
                pocket = true;
            } else if (h.type == HitType::Ball && depth + 1 < cfg.maxComboDepth) {
                if (cfg.showGhostBalls) {
                    result.ghostBalls.push_back(
                        {end, kBallRadius, depth + 1, false, balls[h.index].number});
                }
                Vec2 next = norm(balls[h.index].pos - end);
                pocket = self(self, h.index, balls[h.index].pos, next, depth + 1, mask);
            }
            if (pocket) {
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
    Vec2 o = balls[cue].pos, d = aim;
    for (int bounce = 0; bounce < 64; bounce++) {
        Hit h = find(o, d, 1u << cue, 4);
        Vec2 end = o + d * h.t;
        SegmentKind kind = bounce ? SegmentKind::CueBank : SegmentKind::CueInitial;
        if (h.type == HitType::Pocket) {
            kind = SegmentKind::CueScratch;
        }
        if (cfg.showCuePath || h.type == HitType::Pocket) {
            result.segments.push_back({o, end, kind, 0, false, balls[cue].number});
        }
        if (h.type == HitType::Pocket) {
            result.cueScratchWarning = true;
            highlight(h.index, true);
            break;
        }
        if (h.type == HitType::Ball) {
            size_t ghost = result.ghostBalls.size();
            if (cfg.showGhostBalls) {
                result.ghostBalls.push_back({end, kBallRadius, 0, false, balls[h.index].number});
            }
            Vec2 od = norm(balls[h.index].pos - end), def = d - od * dot(d, od);
            if (cfg.showCueDeflection && len(def) > .02f) {
                Vec2 dd = norm(def), p = end + dd * eps;
                float remaining = std::max(0.f, cfg.maxCueDeflectLength);
                size_t begin = result.segments.size();
                for (int b = 0; b < 64 && remaining > eps; b++) {
                    Hit q = find(p, dd, (1u << cue) | (1u << h.index), remaining);
                    Vec2 e = p + dd * q.t;
                    result.segments.push_back(
                        {p, e, SegmentKind::CueDeflection, 0, false, balls[cue].number});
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
                    if (q.type != HitType::Rail || b >= cfg.maxCueDeflectBounces) {
                        break;
                    }
                    dd = norm(dd - q.normal * (2 * dot(dd, q.normal)));
                    p = e + q.normal * eps;
                }
            }
            if (object(object, h.index, balls[h.index].pos, od, 0, (1u << cue)) &&
                cfg.showGhostBalls) {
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
