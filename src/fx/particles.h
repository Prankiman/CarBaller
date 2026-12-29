#pragma once
// Cheap billboard particles: boost flame, car-ball contact sparks, and
// semi-opaque flip corner streaks.

#include "../core/math.h"
#include "../render/gl_utils.h"

#include <vector>

enum class ParticleKind : unsigned char {
    Glow = 0,    // additive soft radial glow (boost flame)
    Spark = 1,   // additive bright elongated spark (car-ball contact)
    Streak = 2,  // semi-opaque translucent streak (flip corners)
};

struct Particle {
    V3 pos, vel;
    V3 dir{1, 0, 0};             // orientation for sparks/streaks
    float life = 0, maxLife = 1;
    float size0 = 10, size1 = 20; // width/diameter at birth and death
    float length = 0;            // streak/spark length (0 = square billboard)
    float drag = 0, grav = 0;
    ParticleKind kind = ParticleKind::Glow;
};

class ParticleSystem {
public:
    void clear() { ps_.clear(); }

    // Boost exhaust: cone behind the car. dirBack points away from the car's nose.
    void spawnBoost(const V3& pos, const V3& dirBack, int count);

    // Contact sparks exploding from the car-ball contact point.
    void spawnContactSparks(const V3& pos, float strength, int quality);

    // One short streak from each of the car's four corners during a flip,
    // oriented along each corner's instantaneous velocity.
    void spawnFlipStreaks(const V3& carPos, const V3& carF, const V3& carR,
                          const V3& carU, const V3& carVel,
                          const V3& carAngVel);

    void update(float dt);

    int count() const { return int(ps_.size()); }

    // Build camera-facing quads (dynamic geometry). translucent=false gives
    // the additive pass (glows/sparks), true gives the alpha-blended streak pass.
    void buildQuads(const V3& right, const V3& up,
                    std::vector<Vertex>& outVerts, std::vector<uint32_t>& outIdx,
                    bool translucent) const;

private:
    std::vector<Particle> ps_;
    static constexpr size_t MAX_P = 800;
    unsigned rngState_ = 12345;
    float frand() {  // xorshift
        rngState_ ^= rngState_ << 13;
        rngState_ ^= rngState_ >> 17;
        rngState_ ^= rngState_ << 5;
        return (rngState_ & 0xFFFFFF) / float(0xFFFFFF);
    }
    float frand(float a, float b) { return a + (b - a) * frand(); }
};
