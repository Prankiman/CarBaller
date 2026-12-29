#include "particles.h"

#include <cmath>

void ParticleSystem::spawnBoost(const V3& pos, const V3& dirBack, int count) {
    V3 up(0, 0, 1);
    V3 side = dirBack.cross(up);
    if (side.len() < 1e-3f) side = V3(1, 0, 0);
    side = side.norm();

    for (int i = 0; i < count && ps_.size() < MAX_P; i++) {
        Particle p;
        p.kind = ParticleKind::Glow;
        p.pos = pos + side * frand(-4, 4) + up * frand(-4, 4) + dirBack * frand(0, 5);
        p.vel = dirBack * frand(320, 540) + side * frand(-35, 35) + up * frand(-35, 35);
        p.life = p.maxLife = frand(0.14f, 0.30f);
        p.size0 = frand(4, 6.5f);
        p.size1 = frand(10, 17);
        p.drag = 5.5f;
        p.grav = 60;
        ps_.push_back(p);
    }
}

void ParticleSystem::spawnContactSparks(const V3& pos, float strength, int quality) {
    int n = 10 + quality * 8;
    float speedScale = clampf(strength / 2500.0f, 0.25f, 1.7f);
    for (int i = 0; i < n && ps_.size() < MAX_P; i++) {
        Particle p;
        p.kind = ParticleKind::Spark;
        // Random direction biased upward/outward from the contact point.
        float th = frand(0, 2 * (float)M_PI);
        float z = frand(-0.55f, 1.0f);
        V3 dir(std::cos(th), std::sin(th), z);
        dir = dir.norm();
        p.pos = pos + dir * frand(0, 5);
        p.vel = dir * frand(340, 1150) * speedScale;
        p.dir = dir;
        p.life = p.maxLife = frand(0.16f, 0.42f);
        p.size0 = frand(2.0f, 3.9f);
        p.size1 = frand(0.5f, 1.0f);
        p.length = frand(10, 24);
        p.drag = 1.8f;
        p.grav = -1600;
        ps_.push_back(p);
    }
}

void ParticleSystem::spawnFlipStreaks(const V3& carPos, const V3& carF,
                                      const V3& carR, const V3& carU,
                                      const V3& carVel,
                                      const V3& carAngVel) {
    // Four car corners: two at the nose plane, two slightly raised at the rear
    // (matching Rocket League's dodge corner offsets).
    const V3 offsets[4] = {
        carF * 64.0f + carR * 32.0f,
        carF * 64.0f - carR * 32.0f,
        carF * -64.0f + carR * 32.0f + carU * 32.0f,
        carF * -64.0f - carR * 32.0f + carU * 32.0f,
    };
    for (int i = 0; i < 4 && ps_.size() < MAX_P; i++) {
        const V3 corner = carPos + offsets[i];
        // Corner velocity includes the car's angular velocity, so a flip in
        // place still gets tangent streaks rather than stationary dots.
        const V3 cornerVel = carVel + carAngVel.cross(offsets[i]);
        const float speed = cornerVel.len();
        const V3 dir = speed > 20.0f ? cornerVel / speed : carF;
        const float len = clampf(speed * 0.045f, 8.0f, 46.0f) + frand(-2, 2);
        Particle p;
        p.kind = ParticleKind::Streak;
        p.dir = dir;
        p.length = len;
        p.size0 = frand(2.0f, 3.4f);
        p.size1 = p.size0 * 0.55f;
        // Head sits at the corner and the streak trails behind the motion.
        p.pos = corner - dir * (len * 0.5f);
        p.vel = cornerVel * 0.12f + dir * frand(-20, 20);
        p.life = p.maxLife = frand(0.14f, 0.22f);
        p.drag = 2.0f;
        p.grav = 0;
        ps_.push_back(p);
    }
}

void ParticleSystem::update(float dt) {
    for (size_t i = 0; i < ps_.size();) {
        Particle& p = ps_[i];
        p.life -= dt;
        if (p.life <= 0) {
            ps_[i] = ps_.back();
            ps_.pop_back();
            continue;
        }
        p.vel += V3(0, 0, p.grav) * dt;
        if (p.drag > 0) p.vel *= std::exp(-p.drag * dt);
        p.pos += p.vel * dt;
        if (p.kind == ParticleKind::Spark && p.vel.len() > 1e-3f)
            p.dir = p.vel.norm();
        i++;
    }
}

void ParticleSystem::buildQuads(const V3& right, const V3& up,
                                std::vector<Vertex>& outVerts,
                                std::vector<uint32_t>& outIdx,
                                bool translucent) const {
    outVerts.reserve(outVerts.size() + ps_.size() * 4);
    outIdx.reserve(outIdx.size() + ps_.size() * 6);
    const V3 forward = right.cross(up).norm();

    for (const Particle& p : ps_) {
        const bool isStreak = p.kind == ParticleKind::Streak;
        if (isStreak != translucent) continue;

        float t = clampf(p.life / p.maxLife, 0, 1);   // 1 = fresh
        float size = lerpf(p.size1, p.size0, t);
        float r, g, b, a;
        if (p.kind == ParticleKind::Glow) {
            // young: bright yellow-white, old: deep orange
            r = 1.0f;
            g = lerpf(0.38f, 0.88f, t);
            b = lerpf(0.06f, 0.45f, t);
            a = t * t * 0.9f;
        } else if (p.kind == ParticleKind::Spark) {
            // Hot white-gold sparks cooling to orange as they die.
            r = 1.0f;
            g = lerpf(0.50f, 0.95f, t);
            b = lerpf(0.12f, 0.65f, t);
            a = t * 0.95f;
        } else {
            // Semi-opaque pale cyan-white trail.
            r = 0.82f;
            g = 0.92f;
            b = 1.0f;
            a = 0.45f * std::sqrt(t);
        }

        uint32_t base = uint32_t(outVerts.size());
        auto push = [&](const V3& w, float u, float v) {
            Vertex vert{};
            vert.px = w.x; vert.py = w.y; vert.pz = w.z;
            vert.nx = 0; vert.ny = 0; vert.nz = 1;
            vert.u = u; vert.v = v;
            vert.r = r; vert.g = g; vert.b = b; vert.a = a;
            outVerts.push_back(vert);
        };
        if (p.length > 0 && p.dir.len() > 1e-4f) {
            const V3 dir = p.dir.norm();
            V3 side = dir.cross(forward);
            if (side.len() < 1e-3f) side = right;
            side = side.norm();
            const float len = p.length * lerpf(0.35f, 1.0f, t);
            const V3 halfLen = dir * (len * 0.5f);
            const V3 halfW = side * (size * 0.5f);
            push(p.pos - halfLen - halfW, 0, 0);
            push(p.pos + halfLen - halfW, 1, 0);
            push(p.pos + halfLen + halfW, 1, 1);
            push(p.pos - halfLen + halfW, 0, 1);
        } else {
            const V3 halfR = right * (size * 0.5f);
            const V3 halfU = up * (size * 0.5f);
            push(p.pos - halfR - halfU, 0, 0);
            push(p.pos + halfR - halfU, 1, 0);
            push(p.pos + halfR + halfU, 1, 1);
            push(p.pos - halfR + halfU, 0, 1);
        }
        outIdx.push_back(base);
        outIdx.push_back(base + 1);
        outIdx.push_back(base + 2);
        outIdx.push_back(base);
        outIdx.push_back(base + 2);
        outIdx.push_back(base + 3);
    }
}
