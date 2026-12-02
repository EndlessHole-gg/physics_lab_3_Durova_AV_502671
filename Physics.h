#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <vector>

enum class SimMode {
    DISCRETE = 1,
    CCD = 2,
    MULTIRATE = 3
};

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;
};

struct Wall {
    float x = 0.0f;
    float y = 0.0f;
    float w = 10.0f;
    float h = 360.0f;
};

struct Body {
    Vec2 pos{};
    Vec2 vel{};
    float r = 6.0f;
    float mass = 1.0f;
    float e = 0.85f;
};

struct SimState {
    SimMode mode = SimMode::DISCRETE;
    float margin = 30.0f;
    Wall thinWall{};
    std::vector<Body> statics;
    std::vector<Body> normal60;
    std::vector<Body> fast240;
    float acc60 = 0.0f;
    float acc240 = 0.0f;
    double physMs = 0.0;
    int steps60 = 0;
    int steps240 = 0;
    int ccdIters = 0;
    int tunnelEvents = 0;
    int hits = 0;
    float restitution = 0.85f;
    float gravity = 0.0f;
    bool fastAt240 = true;
};

inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : (v > hi ? hi : v);
}

inline void applyRestitution(SimState& s) {
    for (auto& b : s.normal60) b.e = s.restitution;
    for (auto& b : s.fast240) b.e = s.restitution;
    for (auto& st : s.statics) st.e = s.restitution;
}

inline void initSim(SimState& s, int w, int h) {
    s.statics.clear();
    s.normal60.clear();
    s.fast240.clear();
    s.acc60 = 0.0f;
    s.acc240 = 0.0f;
    s.steps60 = 0;
    s.steps240 = 0;
    s.ccdIters = 0;
    s.tunnelEvents = 0;
    s.hits = 0;

    float m = s.margin;
    s.thinWall = { w * 0.5f - 5.0f, m + 60.0f, 10.0f, float(h) - 2.0f * (m + 60.0f) };

    s.statics = {
        {{w * 0.21f, h * 0.22f}, {0, 0}, 36.0f, 0.0f, s.restitution},
        {{w * 0.39f, h * 0.28f}, {0, 0}, 34.0f, 0.0f, s.restitution},
        {{w * 0.56f, h * 0.26f}, {0, 0}, 36.0f, 0.0f, s.restitution},
        {{w * 0.10f, h * 0.74f}, {0, 0}, 35.0f, 0.0f, s.restitution},
        {{w * 0.38f, h * 0.83f}, {0, 0}, 38.0f, 0.0f, s.restitution}
    };

    std::mt19937 rng(12345);
    std::uniform_real_distribution<float> distR(9.0f, 16.0f);
    std::uniform_real_distribution<float> distX(m + 25.0f, float(w) - m - 25.0f);
    std::uniform_real_distribution<float> distY(m + 25.0f, float(h) - m - 25.0f);
    std::uniform_real_distribution<float> distV(-120.0f, 120.0f);

    for (int i = 0; i < 30; ++i) {
        Body b;
        b.r = distR(rng);
        b.mass = b.r * b.r;
        b.e = s.restitution;
        b.pos = { distX(rng), distY(rng) };
        if (std::fabs(b.pos.x - (s.thinWall.x + 5.0f)) < b.r + 15.0f) {
            b.pos.x += (i % 2 == 0) ? -45.0f : 45.0f;
        }
        b.vel = { distV(rng), distV(rng) };
        s.normal60.push_back(b);
    }

    float angles[3] = { 0.22f, -0.35f, 2.75f };
    Vec2 starts[3] = {
        {w * 0.24f, h * 0.71f},
        {w * 0.63f, h * 0.30f},
        {w * 0.84f, h * 0.32f}
    };
    for (int i = 0; i < 3; ++i) {
        Body b;
        b.r = 5.5f;
        b.mass = b.r * b.r;
        b.e = s.restitution;
        b.pos = starts[i];
        b.vel = { std::cos(angles[i]) * 2000.0f, std::sin(angles[i]) * 2000.0f };
        s.fast240.push_back(b);
    }
}

inline void bounceBounds(Body& b, float m, int w, int h) {
    if (b.pos.x - b.r < m) { b.pos.x = m + b.r; b.vel.x = -b.vel.x * b.e; }
    if (b.pos.x + b.r > float(w) - m) { b.pos.x = float(w) - m - b.r; b.vel.x = -b.vel.x * b.e; }
    if (b.pos.y - b.r < m) { b.pos.y = m + b.r; b.vel.y = -b.vel.y * b.e; }
    if (b.pos.y + b.r > float(h) - m) { b.pos.y = float(h) - m - b.r; b.vel.y = -b.vel.y * b.e; }
}

inline bool resolveCircleWall(Body& b, const Wall& wall) {
    float cx = clampf(b.pos.x, wall.x, wall.x + wall.w);
    float cy = clampf(b.pos.y, wall.y, wall.y + wall.h);
    float dx = b.pos.x - cx;
    float dy = b.pos.y - cy;
    float d2 = dx * dx + dy * dy;
    if (d2 < b.r * b.r && d2 > 1e-6f) {
        float d = std::sqrt(d2);
        float nx = dx / d, ny = dy / d;
        b.pos.x += nx * (b.r - d);
        b.pos.y += ny * (b.r - d);
        float vn = b.vel.x * nx + b.vel.y * ny;
        if (vn < 0.0f) {
            b.vel.x -= (1.0f + b.e) * vn * nx;
            b.vel.y -= (1.0f + b.e) * vn * ny;
        }
        return true;
    }
    return false;
}

inline void resolveCircleStatic(Body& b, const Body& st) {
    float dx = b.pos.x - st.pos.x;
    float dy = b.pos.y - st.pos.y;
    float minD = b.r + st.r;
    float d2 = dx * dx + dy * dy;
    if (d2 < minD * minD && d2 > 1e-6f) {
        float d = std::sqrt(d2);
        float nx = dx / d, ny = dy / d;
        b.pos.x += nx * (minD - d);
        b.pos.y += ny * (minD - d);
        float vn = b.vel.x * nx + b.vel.y * ny;
        if (vn < 0.0f) {
            b.vel.x -= (1.0f + b.e) * vn * nx;
            b.vel.y -= (1.0f + b.e) * vn * ny;
        }
    }
}

inline void resolveCirclePair(Body& a, Body& b) {
    float dx = b.pos.x - a.pos.x;
    float dy = b.pos.y - a.pos.y;
    float minD = a.r + b.r;
    float d2 = dx * dx + dy * dy;
    if (d2 < minD * minD && d2 > 1e-6f) {
        float d = std::sqrt(d2);
        float nx = dx / d, ny = dy / d;
        float pen = (minD - d) * 0.5f;
        a.pos.x -= nx * pen; a.pos.y -= ny * pen;
        b.pos.x += nx * pen; b.pos.y += ny * pen;

        float rvx = b.vel.x - a.vel.x;
        float rvy = b.vel.y - a.vel.y;
        float vn = rvx * nx + rvy * ny;
        if (vn < 0.0f) {
            float invM1 = 1.0f / a.mass;
            float invM2 = 1.0f / b.mass;
            float j = -(1.0f + a.e) * vn / (invM1 + invM2);
            a.vel.x -= j * invM1 * nx; a.vel.y -= j * invM1 * ny;
            b.vel.x += j * invM2 * nx; b.vel.y += j * invM2 * ny;
        }
    }
}

inline void stepWallCcd(Body& b, const Wall& wall, float dt, int& hits, int& ccdIters) {
    float rem = dt;
    for (int iter = 0; iter < 8 && rem > 1e-6f; ++iter) {
        ++ccdIters;
        float tHit = -1.0f;
        float nx = 0.0f;

        if (b.vel.x > 1e-5f) {
            float t = (wall.x - b.r - b.pos.x) / b.vel.x;
            float y = b.pos.y + b.vel.y * t;
            if (t >= 0.0f && t <= rem && y + b.r >= wall.y && y - b.r <= wall.y + wall.h) {
                tHit = t; nx = -1.0f;
            }
        }
        else if (b.vel.x < -1e-5f) {
            float t = (wall.x + wall.w + b.r - b.pos.x) / b.vel.x;
            float y = b.pos.y + b.vel.y * t;
            if (t >= 0.0f && t <= rem && y + b.r >= wall.y && y - b.r <= wall.y + wall.h) {
                tHit = t; nx = 1.0f;
            }
        }

        if (tHit >= 0.0f) {
            b.pos.x += b.vel.x * tHit + nx * 0.05f;
            b.pos.y += b.vel.y * tHit;
            b.vel.x = -b.vel.x * b.e;
            rem -= tHit;
            ++hits;
        }
        else {
            b.pos.x += b.vel.x * rem;
            b.pos.y += b.vel.y * rem;
            rem = 0.0f;
        }
    }
}

inline void stepDiscreteFast(Body& b, SimState& s, float dt, int w, int h) {
    float prevX = b.pos.x;
    b.vel.y += s.gravity * dt;
    b.pos.x += b.vel.x * dt;
    b.pos.y += b.vel.y * dt;

    bool hit = resolveCircleWall(b, s.thinWall);
    if (hit) {
        ++s.hits;
    }
    else {
        float wx1 = s.thinWall.x;
        float wx2 = s.thinWall.x + s.thinWall.w;
        bool crossed = (prevX + b.r <= wx1 && b.pos.x - b.r >= wx2) ||
            (prevX - b.r >= wx2 && b.pos.x + b.r <= wx1);
        if (crossed && b.pos.y + b.r >= s.thinWall.y && b.pos.y - b.r <= s.thinWall.y + s.thinWall.h) {
            ++s.tunnelEvents;
        }
    }

    bounceBounds(b, s.margin, w, h);
    for (const auto& st : s.statics) resolveCircleStatic(b, st);
    for (const auto& n : s.normal60) resolveCircleStatic(b, n);
}

inline void stepNormals60(SimState& s, float dt60, int w, int h) {
    for (auto& b : s.normal60) {
        b.vel.y += s.gravity * dt60;
        b.pos.x += b.vel.x * dt60;
        b.pos.y += b.vel.y * dt60;
        bounceBounds(b, s.margin, w, h);
        resolveCircleWall(b, s.thinWall);
        for (const auto& st : s.statics) resolveCircleStatic(b, st);
    }
    for (size_t i = 0; i < s.normal60.size(); ++i) {
        for (size_t j = i + 1; j < s.normal60.size(); ++j) {
            resolveCirclePair(s.normal60[i], s.normal60[j]);
        }
    }
}

inline void stepSim(SimState& s, float frameDt, int w, int h) {
    auto t0 = std::chrono::high_resolution_clock::now();
    s.steps60 = 0;
    s.steps240 = 0;
    s.ccdIters = 0;

    if (frameDt > 0.05f) frameDt = 0.05f;
    s.acc60 += frameDt;

    const float dt60 = 1.0f / 60.0f;
    const float dt240 = 1.0f / 240.0f;

    while (s.acc60 >= dt60) {
        if (s.mode == SimMode::DISCRETE) {
            for (auto& b : s.fast240) stepDiscreteFast(b, s, dt60, w, h);
            stepNormals60(s, dt60, w, h);
        }
        else if (s.mode == SimMode::CCD) {
            for (auto& b : s.fast240) {
                b.vel.y += s.gravity * dt60;
                stepWallCcd(b, s.thinWall, dt60, s.hits, s.ccdIters);
                bounceBounds(b, s.margin, w, h);
                for (const auto& st : s.statics) resolveCircleStatic(b, st);
                for (const auto& n : s.normal60) resolveCircleStatic(b, n);
            }
            stepNormals60(s, dt60, w, h);
        }
        else {
            if (s.fastAt240) {
                for (int sub = 0; sub < 4; ++sub) {
                    for (auto& b : s.fast240) stepDiscreteFast(b, s, dt240, w, h);
                    ++s.steps240;
                }
            }
            else {
                for (auto& b : s.fast240) stepDiscreteFast(b, s, dt60, w, h);
            }
            stepNormals60(s, dt60, w, h);
        }

        s.acc60 -= dt60;
        ++s.steps60;
    }

    auto t1 = std::chrono::high_resolution_clock::now();
    s.physMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
}