#include "sim.h"

#include "../maploader/map_loader.h"

#include "RocketSim/src/RocketSim.h"
#include "RocketSim/libsrc/bullet3-3.24/BulletCollision/CollisionShapes/btBoxShape.h"

#include <algorithm>
#include <cmath>
#include <filesystem>

using namespace RocketSim;

static V3 toV3(const Vec& v) { return {v.x, v.y, v.z}; }
static Vec toVec(const V3& v) { return Vec(v.x, v.y, v.z); }

// Arena shell planes for the ball-thud detector (soccar). The +-y walls
// carry the goal-mouth cutout; posts and crossbar stay solid.
static constexpr float kShellHalfX = (float)RocketSim::RLConst::ARENA_EXTENT_X;  // 4096
static constexpr float kShellHalfY = (float)RocketSim::RLConst::ARENA_EXTENT_Y;  // 5120 (field)
static constexpr float kShellCeilZ = 2044.0f;              // soccar ceiling height
static constexpr float kGoalHalfW = 893.0f;                // mouth is 1786 wide
static constexpr float kGoalHeight = 642.77f;              // mouth height
static constexpr float kShellMargin = 40.0f;               // uu slack for 120 Hz steps
static constexpr float kThudMinImpact = 250.0f;            // uu/s; below = bounce chatter
static constexpr uint64_t kThudCooldownTicks = 8;          // ~67 ms
// Wheel contacts at or below this height are the floor (a resting car sits at
// ~17 uu); anything higher is a ball/wall/ceiling touch, i.e. a flip reset.
static constexpr float kFloorClearanceZ = 60.0f;
// Car origin above the surface it is resting on (see kFloorClearanceZ).
static constexpr float kCarRestZ = 17.0f;
// Age stops accumulating here: the indicator only needs the first flash.
static constexpr float kFlipResetAgeMax = 10.0f;
// Octane wheel bottoms (mount -4.5, r 12.5 front / -2.0, r 15 rear) sit this
// far below the car origin - i.e. further down than the physics box's bottom
// face, which is ~1.4 uu *above* the origin.
static constexpr float kWheelReachBelowOrigin = 17.0f;
// Slack on the ball test below: suspension travel + the ball's curvature at
// the point where the wheels bite.
static constexpr float kBallContactSlack = 12.0f;

// --- built-in aim trainer geometry -----------------------------------------
// The panel covers almost the whole end wall and hangs just in front of the
// +Y backboard, so every shot that reaches the back of the arena lands on the
// board. The ball drops from just below the ceiling a little over a quarter
// pitch away; the car waits a little ahead of the field midpoint.
static constexpr float kAimBoardHalfW = 3900.0f;       // 7800 of the 8192 wall
static constexpr float kAimBoardHalfH = 950.0f;        // 1900 of the 2044 height
static constexpr float kAimBoardCenterZ = 950.0f;      // panel spans floor..1900
static constexpr float kAimPanelCenterY = 4920.0f;     // 200 uu in front of wall
static constexpr float kAimPanelHalfT = 20.0f;
static constexpr float kAimPanelFrontY = kAimPanelCenterY - kAimPanelHalfT;
static constexpr float kAimBallY = 2300.0f;            // ~2600 from panel face
static constexpr float kAimCarY = 240.0f;              // ~2 Octane lengths ahead of centre
// Default target: roughly 3.5x the ball's cross-sectional area (a touch under
// 4x): the ball's cross-section is pi*91.25^2, a 300x300 square is ~3.44x that.
static constexpr float kAimTargetHalf = 150.0f;
static constexpr float kAimHitPause = 0.55f;
static constexpr float kAimMissPause = 0.75f;
static constexpr float kAimShotTimeout = 9.0f;
static constexpr float kAimRestSpeed = 90.0f;          // uu/s
static constexpr float kAimRestTime = 0.65f;           // seconds below rest speed
static constexpr int kAimPanelGroup = 1;               // collides with car and ball
static constexpr float kAimPad = 18.0f;                // target margin from panel edge

// --- built-in air dribble challenge ----------------------------------------
// The car starts on the blue half facing downfield; the ball is set two Octane
// lengths ahead and then launched with the same speed/angle as freeplay.
static constexpr float kAirCarY = -2000.0f;
static constexpr float kAirBallAhead = 2.0f * 118.0f;  // ~2 car lengths
static constexpr float kAirGroundMargin = 3.0f;        // uu above the floor plane

// --- built-in car control trainer ------------------------------------------
// The player hangs above midfield; ghosts spawn far downfield (+Y, the
// direction the fixed trainer camera looks) and fly straight at the camera.
static constexpr float kCcAnchorZ = 1200.0f;
static constexpr float kCcSpawnDistance = 5000.0f;     // uu ahead of the car
// Score only once the ghost is almost nose-to-nose: an Octane is ~118 uu long,
// so 160 uu between car origins is about 1.35 car lengths.
static constexpr float kCcContactAhead = 160.0f;
static constexpr float kCcTravelDistance = kCcSpawnDistance - kCcContactAhead;
static constexpr float kCcResultPause = 1.15f;         // seconds per result flash
static constexpr float kCcGuideGain = 0.35f;           // radians for full stick

// RocketSim tells us *that* the wheels found contact (isOnGround) but never
// what they touched, so ask geometry: for a reset off the ball, the ball has
// to be sitting against the wheels' side of the physics box, within wheel
// reach. That is what keeps a wall or ceiling plant from lighting the
// indicator - the disc is only for ball resets.
static bool ballAtWheels(const CarState& c, const BallState& b, const CarConfig& cfg,
                         float ballR) {
    // Physics box in car-local space: +X forward, +Y right, +Z roof (-Z wheels).
    const V3 off(cfg.hitboxPosOffset.x, cfg.hitboxPosOffset.y, cfg.hitboxPosOffset.z);
    const V3 half(cfg.hitboxSize.x * 0.5f, cfg.hitboxSize.y * 0.5f, cfg.hitboxSize.z * 0.5f);

    // Ball centre in that frame, measured from the box centre.
    const V3 d = toV3(b.pos) - toV3(c.pos);
    const V3 f = toV3(c.rotMat.forward), r = toV3(c.rotMat.right), u = toV3(c.rotMat.up);
    const V3 q = V3(d.dot(f), d.dot(r), d.dot(u)) - off;

    // Vector from the closest point on the box to the ball centre.
    const V3 v = V3(q.x - clampf(q.x, -half.x, half.x),
                    q.y - clampf(q.y, -half.y, half.y),
                    q.z - clampf(q.z, -half.z, half.z));
    const float dist = v.len();

    // A wheel planted on the ball leaves the ball's centre ~110 uu from the
    // box (wheel reach + the ball radius); anything further was no reset.
    const float reach = kWheelReachBelowOrigin + (off.z - half.z);
    if (dist > ballR + reach + kBallContactSlack) return false;
    // ...and the ball has to be on the side the wheels point at, so a wall or
    // ceiling plant with the ball alongside - or on the roof - never counts.
    return v.z <= -0.3f * dist;
}

// Classify where a car-ball contact sits on the car's physics box. Ball
// contacts on the roof have to be split into the flat roof and the raked
// windshield/hood part of the top face: in car-local +X (forward), the flat
// roof ends around where the detailed Fennec greenhouse starts to slope down
// (~11 uu forward of the origin in the scaled model); anything further
// forward on the top face is the slope. Contact points come from Bullet's
// ball-local manifold point, so rotate them back to world space first.
static void classifyCarContact(const CarState& c, const BallState& b,
                               const CarConfig& cfg, const Vec& relPosOnBall,
                               V3& contactOut, bool& corner, bool& side,
                               bool& roof, bool& roofSlope) {
    const Vec relWorld =
        b.rotMat.forward * relPosOnBall.x +
        b.rotMat.right * relPosOnBall.y +
        b.rotMat.up * relPosOnBall.z;
    const V3 contact = toV3(b.pos + relWorld);
    contactOut = contact;

    const V3 off(cfg.hitboxPosOffset.x, cfg.hitboxPosOffset.y,
                 cfg.hitboxPosOffset.z);
    const V3 half(cfg.hitboxSize.x * 0.5f, cfg.hitboxSize.y * 0.5f,
                  cfg.hitboxSize.z * 0.5f);
    const V3 d = contact - toV3(c.pos);
    const V3 f = toV3(c.rotMat.forward), r = toV3(c.rotMat.right),
             u = toV3(c.rotMat.up);
    const V3 q = V3(d.dot(f), d.dot(r), d.dot(u)) - off;

    // Distance to each pair of box planes. A manifold point on the ball
    // surface sits right on the box face, with a little penetration slack.
    constexpr float kFaceBand = 10.0f;   // uu
    const bool nearX = std::fabs(std::fabs(q.x) - half.x) <= kFaceBand;
    const bool nearY = std::fabs(std::fabs(q.y) - half.y) <= kFaceBand;
    const bool nearZ = std::fabs(std::fabs(q.z) - half.z) <= kFaceBand;
    const int faces = int(nearX) + int(nearY) + int(nearZ);

    corner = faces >= 2;
    side = nearY && !corner;
    roof = false;
    roofSlope = false;
    if (nearZ && !corner) {
        const float carX = q.x + off.x;
        constexpr float kRoofRearX = -44.0f;    // rear edge of the flat roof
        constexpr float kRoofFlatFrontX = 11.0f; // windshield slope begins
        if (carX >= kRoofRearX && carX <= kRoofFlatFrontX) roof = true;
        else roofSlope = true;
    }
}

// Rotation that takes the player's current basis onto the ghost's target basis:
// axis = (sum of current_k x target_k) normalized, angle from the trace. Both
// frames are orthonormal, so this is the shortest rotation between them.
static void ccErrorAxisAngle(const RotMat& cur, const V3& tf, const V3& tr,
                             const V3& tu, V3& axis, float& angleRad) {
    const V3 f = toV3(cur.forward), r = toV3(cur.right), u = toV3(cur.up);
    const V3 v = (f.cross(tf) + r.cross(tr) + u.cross(tu)) * 0.5f;
    const float sinA = v.len();
    const float cosA = clampf((f.dot(tf) + r.dot(tr) + u.dot(tu) - 1.0f) * 0.5f,
                              -1.0f, 1.0f);
    angleRad = std::atan2(sinA, cosA);
    axis = sinA > 1e-6f ? v / sinA : V3(0, 0, 1);
}

bool Sim::init(const std::string& meshDir, int carBody) {
    if (!std::filesystem::exists(std::filesystem::path(meshDir) / "soccar")) {
        std::fprintf(stderr, "[sim] collision meshes not found at %s\n", meshDir.c_str());
        return false;
    }
    RocketSim::Init(meshDir, /*silent=*/false);

    ArenaConfig cfg;
    cfg.noBallRot = false;              // keep ball spin (default is true!)
    cfg.useCustomBoostPads = true;      // -> empty list = no boost pads (freeplay)
    cfg.customBoostPads = {};
    // RocketSim's broadphase is tuned for the soccar arena's AABB sizes and
    // extent; custom maps are orders of magnitude bigger, so use Bullet's DBVT.
    cfg.useCustomBroadphase = false;

    arena_ = Arena::Create(GameMode::SOCCAR, cfg, 120.0f);
    if (!arena_) {
        std::fprintf(stderr, "[sim] Arena::Create failed\n");
        return false;
    }

    // Infinite boost freeplay: write mutators directly (SetMutatorConfig has a
    // carMass bug in Arena.cpp — avoid it entirely).
    arena_->_mutatorConfig.boostUsedPerSecond = 0;
    arena_->_mutatorConfig.carSpawnBoostAmount = 100;
    arena_->_mutatorConfig.demoMode = DemoMode::DISABLED;

    ballR_ = arena_->ball->GetRadius();

    car_ = arena_->AddCar(Team::BLUE,
                          carBody == 1 ? CAR_CONFIG_DOMINUS : CAR_CONFIG_OCTANE);
    if (!car_) {
        std::fprintf(stderr, "[sim] AddCar failed\n");
        return false;
    }
    car_->config.dodgeDeadzone = 0.7f;

    resetShot(0);

    prevCar_ = curCar_ = car_->GetState();
    prevBall_ = curBall_ = arena_->ball->GetState();
    return true;
}

void Sim::shutdown() {
    // Remove the aim panel before the arena (and its Bullet world) goes away.
    stopAimTrainer();
    cc_.active = false;
    // Flat-arena collision bodies belong to this arena; drop the bookkeeping
    // instead of re-adding them to a world that is about to be destroyed.
    air_.active = false;
    flatRemovedRBs_.clear();
    // Map collision owns Bullet objects the arena references: hand them back
    // (and restore the arena's own collision) before the arena goes away.
    releaseMapCollision(arena_, mapCol_);
    mapCol_ = nullptr;
    mapLoaded_ = false;
    mapGen_++;
    map_ = maploader::MapData();
    delete arena_;
    arena_ = nullptr;
    car_ = nullptr;
}

void Sim::stepOnce() {
    prevCar_ = curCar_;
    prevBall_ = curBall_;

    // The car control trainer owns the car: no jump/flip (which would snap the
    // orientation around) and no gravity drift after the step.
    if (cc_.active) {
        car_->controls.jump = false;
        car_->controls.boost = false;
        car_->controls.throttle = 0.0f;
    }

    arena_->Step(1);
    ticksSimulated++;

    if (cc_.active) holdCarControlCar();

    curCar_ = car_->GetState();
    curBall_ = arena_->ball->GetState();

    // Remember the ground under the car while it is standing on something: on
    // a loaded map that plane can be a kilometre below the default arena's,
    // and it is what the camera uses to keep its eye out of the floor.
    if (mapLoaded_ && curCar_.isOnGround) mapFloorZ_ = curCar_.pos.z - kCarRestZ;

    // Unlimited boost keeps the meter full; with it off RocketSim drains the
    // tank at the real RL rate while the boost key is held (see
    // applyFreeplaySettings / MutatorConfig::boostUsedPerSecond).
    if (unlimitedBoost_ && curCar_.boost < RLConst::BOOST_MAX) {
        curCar_.boost = RLConst::BOOST_MAX;
        RocketSim::CarState s = car_->GetState();
        s.boost = RLConst::BOOST_MAX;
        car_->SetState(s);
    }

    // Custom maps: walking into a checkpoint's spawn point marks it reached.
    if (mapLoaded_) updateSessionByProximity();

    // Jump/flip sound triggers: rising edges of RocketSim's jump state.
    if (onCarJump) {
        const bool jumpEdge = (curCar_.isJumping && !prevCar_.isJumping) ||
                              (curCar_.hasDoubleJumped && !prevCar_.hasDoubleJumped);
        if (jumpEdge) onCarJump();
    }
    if (onCarFlip && curCar_.hasFlipped && !prevCar_.hasFlipped) onCarFlip();
    if (onCarSupersonic && curCar_.isSupersonic && !prevCar_.isSupersonic)
        onCarSupersonic();

    // Flip reset (Rocket League's "Flip Reset Indicator" state).
    // RocketSim clears hasJumped/hasDoubleJumped/hasFlipped the tick >=3 wheels
    // find contact, so a car that planted its wheels mid-air genuinely gets its
    // flip back - we only have to notice it. Require that the car had actually
    // jumped (a car that just drove off a ledge never lost its flip), that the
    // contact is well above the floor, and - per the indicator's contract -
    // that the wheels found the BALL: wall and ceiling resets grant the flip
    // all the same, but they never light the disc.
    const bool flipResetObtained =
        curCar_.isOnGround && !prevCar_.isOnGround && prevCar_.hasJumped &&
        curCar_.pos.z > kFloorClearanceZ &&
        ballAtWheels(curCar_, curBall_, car_->config, ballR_);
    if (flipResetObtained) {
        flipResetHeld_ = true;
        flipResetAge_ = 0;
        if (onCarFlipReset) onCarFlipReset();
    } else if (flipResetHeld_) {
        const bool backOnFloor = curCar_.isOnGround && curCar_.pos.z <= kFloorClearanceZ;
        const bool flipUsed = curCar_.hasFlipped || curCar_.hasDoubleJumped;
        if (backOnFloor || flipUsed) {
            flipResetHeld_ = false;
        } else {
            flipResetAge_ = std::min(flipResetAge_ + tickDt, kFlipResetAgeMax);
        }
    }

    const BallHitInfo& hi = curCar_.ballHitInfo;
    const bool freshCarHit = hi.isValid && hi.tickCountWhenHit != lastHitTick_;
    ballHitAge_ = freshCarHit ? 0.0f : std::min(ballHitAge_ + tickDt, 60.0f);

    // Ball vs arena shell (floor/walls/ceiling). Runs first so the fresh
    // car-hit flag can suppress it: car impacts carry their own fx.
    detectSurfaceHit(freshCarHit);

    // Aim trainer scoring rides on the same post-step state.
    if (aim_.active) updateAimTrainer(freshCarHit);
    // Air dribble challenge scoring: first touch starts, ground/grounded car
    // contact stops.
    if (air_.active) updateAirDribble(freshCarHit);
    // Car control trainer: ghost travel, orientation scoring and guidance.
    if (cc_.active) updateCarControl();

    if (freshCarHit) {
        lastHitTick_ = hi.tickCountWhenHit;
        if (onBallHit) {
            BallHitEvent ev;
            ev.pos = toV3(hi.ballPos);
            ev.strength = hi.extraHitVel.Length();
            ev.tick = hi.tickCountWhenHit;
            classifyCarContact(curCar_, curBall_, car_->config,
                               hi.relativePosOnBall, ev.contact, ev.corner,
                               ev.side, ev.roof, ev.roofSlope);
            onBallHit(ev);
        }
    }
}

void Sim::detectSurfaceHit(bool carHitThisTick) {
    if (carHitThisTick || !arena_ || !arena_->ball) return;
    // The challenge arena has no shell; skipping this avoids phantom wall
    // thuds when the ball flies through where the soccar walls used to be.
    if (air_.active) return;
    if (ticksSimulated < lastSurfaceTick_ + kThudCooldownTicks) return;

    const Vec& p = curBall_.pos;
    const Vec& v = prevBall_.vel;   // velocity entering this tick
    const float R = ballR_;

    // An impact counts when the ball sits against a plane (within the
    // margin) AND was moving into it faster than bounce chatter.
    float impact = 0;
    if (p.z - R < kShellMargin)                 impact = std::max(impact, -v.z);  // floor
    if (kShellCeilZ - (p.z + R) < kShellMargin) impact = std::max(impact,  v.z);  // ceiling
    if (kShellHalfX - (p.x + R) < kShellMargin) impact = std::max(impact,  v.x);  // +x wall
    if ((p.x - R) + kShellHalfX < kShellMargin) impact = std::max(impact, -v.x);  // -x wall

    // +-y walls: absent across the goal mouth (x/z inside the opening), and
    // nonexistent once the ball is already beyond the goal line.
    const bool inGoal = std::fabs(p.y) > kShellHalfY;
    const bool inMouth = std::fabs(p.x) < kGoalHalfW && p.z < kGoalHeight;
    if (!inGoal && !inMouth) {
        if (kShellHalfY - (p.y + R) < kShellMargin) impact = std::max(impact,  v.y);
        if ((p.y - R) + kShellHalfY < kShellMargin) impact = std::max(impact, -v.y);
    }

    if (impact < kThudMinImpact) return;
    lastSurfaceTick_ = ticksSimulated;
    if (onBallSurfaceHit) {
        BallSurfaceHitEvent ev;
        ev.strength = impact;
        onBallSurfaceHit(ev);
    }
}

void Sim::advance(double dt) {
    if (paused || !arena_) return;
    accum_ += dt;
    int steps = 0;
    while (accum_ >= tickDt && steps < 8) {
        stepOnce();
        accum_ -= tickDt;
        steps++;
    }
    if (accum_ > tickDt) accum_ = 0;   // dropped too many frames; don't spiral
}

SimSnapshot Sim::snapshot(float alpha) const {
    SimSnapshot s;
    auto lerpState = [&](const PhysState& a, const PhysState& b,
                         V3& pos, V3& vel, V3& ang) {
        pos = V3::lerp(toV3(a.pos), toV3(b.pos), alpha);
        vel = V3::lerp(toV3(a.vel), toV3(b.vel), alpha);
        ang = V3::lerp(toV3(a.angVel), toV3(b.angVel), alpha);
    };
    lerpState(prevCar_, curCar_, s.carPos, s.carVel, s.carAngVel);
    lerpState(prevBall_, curBall_, s.ballPos, s.ballVel, s.ballAngVel);

    V3 f0 = toV3(prevCar_.rotMat.forward), r0 = toV3(prevCar_.rotMat.right), u0 = toV3(prevCar_.rotMat.up);
    V3 f1 = toV3(curCar_.rotMat.forward), r1 = toV3(curCar_.rotMat.right), u1 = toV3(curCar_.rotMat.up);
    lerpFrame(f0, r0, u0, f1, r1, u1, alpha, s.carF, s.carR, s.carU);

    V3 bf0 = toV3(prevBall_.rotMat.forward), br0 = toV3(prevBall_.rotMat.right), bu0 = toV3(prevBall_.rotMat.up);
    V3 bf1 = toV3(curBall_.rotMat.forward), br1 = toV3(curBall_.rotMat.right), bu1 = toV3(curBall_.rotMat.up);
    lerpFrame(bf0, br0, bu0, bf1, br1, bu1, alpha, s.ballF, s.ballR, s.ballU);

    s.boost = curCar_.boost;
    s.onGround = curCar_.isOnGround;
    s.hasMapFloor = mapLoaded_;
    s.floorZ = mapFloorZ_;
    s.boosting = curCar_.isBoosting;
    s.supersonic = curCar_.isSupersonic;
    s.jumping = curCar_.isJumping;
    s.flipping = curCar_.isFlipping;
    s.flipReset = flipResetHeld_;
    s.flipResetAge = flipResetAge_;

    const BallHitInfo& hi = curCar_.ballHitInfo;
    s.ballHitValid = hi.isValid && hi.tickCountWhenHit == lastHitTick_;
    s.ballHitAge = ballHitAge_;
    if (s.ballHitValid) {
        s.ballHitPos = toV3(hi.ballPos);
        s.ballHitStrength = hi.extraHitVel.Length();
    }
    if (hi.isValid) {
        // relativePosOnBall is in ball-local space; rotate it by the rendered
        // ball's interpolated frame to get the world-space contact point.
        const Vec& rp = hi.relativePosOnBall;
        const V3 rel = s.ballF * rp.x + s.ballR * rp.y + s.ballU * rp.z;
        s.ballHitContact = s.ballPos + rel;
        s.ballHitY = std::max(-1.0f, std::min(1.0f, rel.z / ballR_));
    }
    return s;
}

// ---------------------------------------------------------------- freeplay

V3 Sim::spawnPosForPreset(int presetIndex) const {
    switch (presetIndex % presetCount()) {
        case 0: return {-2048, -2560, RLConst::CAR_SPAWN_REST_Z};   // blue corner kickoff
        case 1: return { 2048,  2560, RLConst::CAR_SPAWN_REST_Z};   // orange corner kickoff
        case 2: return {    0, -2048, RLConst::CAR_SPAWN_REST_Z};   // midfield, blue half
        case 3: return {    0,  2048, RLConst::CAR_SPAWN_REST_Z};   // midfield, orange half
        case 4: return {    0,     0, 1200};                        // dropped from the air
        case 5: return {    0, -4600, RLConst::CAR_SPAWN_REST_Z};   // in front of blue net
        default: return {0, -2560, RLConst::CAR_SPAWN_REST_Z};
    }
}

float Sim::spawnYawForPreset(int presetIndex) const {
    switch (presetIndex % presetCount()) {
        case 0: return 0.25f * (float)M_PI;              // face center
        case 1: return -0.75f * (float)M_PI;             // face center
        case 2: return 0.5f * (float)M_PI;               // face orange goal
        case 3: return -0.5f * (float)M_PI;              // face blue goal
        case 4: return 0.5f * (float)M_PI;
        case 5: return 0.5f * (float)M_PI;
        default: return 0.5f * (float)M_PI;
    }
}

// Reset Shot: car to a kickoff/drop preset, ball back to the middle at rest -
// every press is the same clean shot (or kickoff) to play.
void Sim::resetShot(int presetIndex) {
    if (!car_) return;

    // With a custom map loaded the preset is meaningless: Reset Shot returns
    // to the last checkpoint the car reached, which owns both a car spawn and
    // (when the map provides one) a ball placement.
    V3 spawn = spawnPosForPreset(presetIndex);
    float yaw = spawnYawForPreset(presetIndex);
    bool ballAtCheckpoint = false;
    V3 ballSpawn;

    if (mapLoaded_ && !map_.sessions.empty()) {
        if (session_ < 0 || session_ >= (int)map_.sessions.size()) session_ = 0;
        const maploader::MapSession& ms = map_.sessions[(size_t)session_];
        if (ms.hasCar) {
            spawn = ms.carPos;
            yaw = ms.carYawRad;
        }
        if (ms.hasBall) {
            ballAtCheckpoint = true;
            ballSpawn = ms.ballPos;
        }
    }

    CarState s = car_->GetState();
    s.pos = toVec(spawn);
    s.rotMat = Angle(yaw, 0, 0).ToRotMat();
    s.vel = Vec(0, 0, 0);
    s.angVel = Vec(0, 0, 0);
    s.flipRelTorque = Vec(0, 0, 0);

    s.isOnGround = true;
    s.hasJumped = false;
    s.hasDoubleJumped = false;
    s.hasFlipped = false;
    s.isFlipping = false;
    s.isJumping = false;
    s.isAutoFlipping = false;
    s.autoFlipTimer = 0;
    s.jumpTime = 0;
    s.flipTime = 0;
    s.airTime = 0;
    s.airTimeSinceJump = 0;
    s.boost = 100;
    s.isBoosting = false;
    s.boostingTime = 0;
    s.isDemoed = false;
    s.isSupersonic = false;
    s.supersonicTime = 0;
    s.handbrakeVal = 0;
    s.worldContact.hasContact = true;
    s.worldContact.contactNormal = Vec(0, 0, 1);

    car_->SetState(s);
    car_->controls = CarControls();

    if (arena_ && arena_->ball) {
        // Default arena: the middle at rest. Custom map: the checkpoint's own
        // ball placement, or - when the map provides none - set down a short
        // way in front of the car. Directly above the car would spawn the ball
        // inside the roof and leave it resting on top of the car.
        Vec ballPos(0, 0, RLConst::BALL_REST_Z);
        if (mapLoaded_ && !ballAtCheckpoint) {
            const float cy = std::cos(yaw), sy = std::sin(yaw);
            ballPos = Vec(spawn.x + 320.0f * cy, spawn.y + 320.0f * sy, spawn.z + ballR_);
        }
        if (ballAtCheckpoint) ballPos = toVec(ballSpawn);

        BallState bs;
        bs.pos = ballPos;
        bs.rotMat = RotMat::GetIdentity();
        bs.vel = Vec(0, 0, 0);
        bs.angVel = Vec(0, 0, 0);
        arena_->ball->SetState(bs);
    }

    flipResetHeld_ = false;
    flipResetAge_ = 0;
    lastSurfaceTick_ = ticksSimulated;   // the fresh ball drop is not an impact
    ballHitAge_ = 999.0f;

    prevCar_ = curCar_ = car_->GetState();
    if (arena_ && arena_->ball) prevBall_ = curBall_ = arena_->ball->GetState();
    accum_ = 0;
}

// --- custom maps ------------------------------------------------------------

// Radius (squared, uu) within which reaching a checkpoint's spawn marks it
// reached - matched to how far apart the PlayerSpawn/BallSpawn pairs sit.
static constexpr float kCheckpointReach = 600.0f;

bool Sim::loadMap(const std::string& path, std::string* err) {
    std::string local;
    if (!err) err = &local;
    err->clear();

    maploader::MapData data;
    std::string perr;
    if (!::maploader::loadMap(path, &data, &perr)) {
        // A failed load always ends on the default arena - never leave a
        // half-loaded map behind.
        unloadMap();
        *err = perr.empty() ? "could not read package" : perr;
        return false;
    }
    return applyMap(std::move(data), err);
}

bool Sim::applyMap(maploader::MapData&& data, std::string* err) {
    std::string local;
    if (!err) err = &local;
    err->clear();
    if (!arena_) {
        *err = "simulation not ready";
        return false;
    }

    // Put the arena back on its built-in collision first so the swap is
    // always against a clean baseline, then bring in the map's geometry.
    unloadMap();

    std::string merr;
    mapCol_ = applyMapCollision(arena_, data, &merr);
    if (!mapCol_) {
        *err = merr.empty() ? "map has no collidable geometry" : merr;
        return false;
    }

    map_ = std::move(data);
    mapLoaded_ = true;
    mapFloorZ_ = 0.0f;               // new map: forget the old map's surface
    mapGen_++;                       // a different map: re-upload, re-collide
    session_ = 0;
    resetShot(0);
    return true;
}

void Sim::unloadMap() {
    // A custom map and the built-in modes cannot coexist; loading or
    // unloading a map always ends them first.
    if (aim_.active) stopAimTrainer();
    if (air_.active) stopAirDribble();
    if (cc_.active) stopCarControlTrainer();
    releaseMapCollision(arena_, mapCol_);
    mapCol_ = nullptr;
    mapLoaded_ = false;
    mapFloorZ_ = 0.0f;               // back on the default arena floor
    mapGen_++;
    session_ = 0;
    map_ = maploader::MapData();
    if (car_) resetShot(0);
}

void Sim::cycleSession(int delta) {
    if (!mapLoaded_ || map_.sessions.empty() || delta == 0) return;
    const int n = (int)map_.sessions.size();
    session_ = (((session_ + delta) % n) + n) % n;
    resetShot(session_);
}

// A checkpoint is reached by proximity, but it only takes over when it is
// strictly the closest one to the car. Without that comparison two points
// inside each other's reach (PathNodes cluster several per platform) hand the
// session back and forth every frame, firing the callback the whole way.
void Sim::updateSessionByProximity() {
    if (map_.sessions.empty()) return;
    if (session_ < 0 || session_ >= (int)map_.sessions.size()) session_ = 0;
    const V3 p(curCar_.pos.x, curCar_.pos.y, curCar_.pos.z);
    const V3 here = map_.sessions[(size_t)session_].carPos - p;
    const float here2 = here.dot(here);

    int best = -1;
    float best2 = 0.f;
    for (size_t i = 0; i < map_.sessions.size(); i++) {
        if ((int)i == session_) continue;
        const maploader::MapSession& s = map_.sessions[i];
        const float reach = s.reach > 0.f ? s.reach : kCheckpointReach;
        const V3 d = s.carPos - p;
        const float d2 = d.dot(d);
        if (d2 > reach * reach) continue;
        if (best < 0 || d2 < best2) {
            best = (int)i;
            best2 = d2;
        }
    }

    if (best >= 0 && best2 < here2) {
        session_ = best;
        if (onCheckpointReached)
            onCheckpointReached(session_, (int)map_.sessions.size());
    }
}

void Sim::launchBall(const FreeplaySettings& fs) {
    if (!arena_ || !arena_->ball) return;
    // Launch in place: the ball keeps exactly where it already is - on the
    // floor, on your roof, mid-chase - and is only given the launch velocity,
    // so it never teleports back to the middle.
    BallState bs = arena_->ball->GetState();
    bs.angVel = Vec(0, 0, 0);

    // fire downfield relative to the car's half
    float dirY = (curCar_.pos.y < 0) ? 1.0f : -1.0f;
    float ang = clampf(fs.launchAngle, -90, 90) * (float)M_PI / 180.0f;
    float sp = clampf(fs.launchSpeed, 0, 6000);
    bs.vel = Vec(0, dirY * std::cos(ang) * sp, std::sin(ang) * sp);

    arena_->ball->SetState(bs);
    prevBall_ = curBall_ = arena_->ball->GetState();
    // Artificial launch: suppress thuds for the next few ticks so a
    // downward launch can't fake an impact against the floor it starts on.
    lastSurfaceTick_ = ticksSimulated;
}

void Sim::startDribble() {
    if (!arena_ || !arena_->ball || !car_) return;
    CarState cs = car_->GetState();
    BallState bs;

    V3 up = toV3(cs.rotMat.up);
    V3 fwd = toV3(cs.rotMat.forward);
    // roof of the Octane hitbox: hitbox offset z + half height
    float roofOffset = 20.755f + 38.6591f * 0.5f;
    float ballR = arena_->ball->GetRadius();

    V3 p = toV3(cs.pos) + up * (roofOffset + ballR + 6.0f) + fwd * 20.0f;
    bs.pos = toVec(p);
    bs.rotMat = RotMat::GetIdentity();
    bs.vel = cs.vel;
    bs.angVel = Vec(0, 0, 0);

    arena_->ball->SetState(bs);
    prevBall_ = curBall_ = arena_->ball->GetState();
}

// Take Possession: drop the ball directly in front of the car - on the floor
// when we're grounded, or at our own height when we're mid-air (an aerial to
// chase). The car keeps whatever it was doing.
void Sim::takePossession() {
    if (!arena_ || !arena_->ball || !car_) return;
    CarState cs = car_->GetState();

    // "In front" flattened to the horizontal plane. With the nose pointed
    // near-vertical (wall/ceiling play) aim across the pitch instead: from
    // the car towards wherever the ball currently is, +X as a last resort.
    V3 f = toV3(cs.rotMat.forward);
    V3 dir(f.x, f.y, 0);
    if (dir.len() < 0.15f) {
        V3 d = toV3(arena_->ball->GetState().pos) - toV3(cs.pos);
        dir = V3(d.x, d.y, 0);
        if (dir.len() < 0.15f) dir = V3(1, 0, 0);
    }
    dir = dir.norm();

    const float ballR = arena_->ball->GetRadius();
    // Past the nose (Octane half length ~59 uu) + the ball's own radius, plus
    // a cushion, so it lands clear of the car and stays an easy first touch.
    constexpr float kCushion = 170.0f;
    const float ahead = 59.0f + ballR + kCushion;
    V3 p = toV3(cs.pos) + dir * ahead;
    const float z = std::max(cs.pos.z, RLConst::BALL_REST_Z);

    BallState bs;
    bs.pos = Vec(p.x, p.y, z);
    bs.rotMat = RotMat::GetIdentity();
    bs.vel = Vec(0, 0, 0);
    bs.angVel = Vec(0, 0, 0);
    arena_->ball->SetState(bs);
    prevBall_ = curBall_ = arena_->ball->GetState();
}

void Sim::applyFreeplaySettings(const FreeplaySettings& fs) {
    unlimitedBoost_ = fs.unlimitedBoost;
    if (arena_) {
        // RocketSim's real-RL burn rate is RLConst::BOOST_USED_PER_SECOND
        // (BOOST_MAX / 3, i.e. a full 100 tank lasts 3 seconds of boosting).
        // Unlimited boost is RocketSim's freeplay preset: no drain at all.
        arena_->_mutatorConfig.boostUsedPerSecond =
            fs.unlimitedBoost ? 0.0f : RLConst::BOOST_USED_PER_SECOND;
        arena_->_mutatorConfig.carSpawnBoostAmount = RLConst::BOOST_MAX;
    }
    // Turning unlimited off leaves whatever is in the tank; turning it on (or
    // restarting a freeplay session) tops it up immediately.
    if (fs.unlimitedBoost) refillBoost(RLConst::BOOST_MAX);
}

void Sim::refillBoost(float amount) {
    if (!car_) return;
    const float target =
        unlimitedBoost_ ? RLConst::BOOST_MAX
                        : clampf(amount, 0.0f, RLConst::BOOST_MAX);
    CarState s = car_->GetState();
    s.boost = target;
    car_->SetState(s);
    curCar_.boost = target;
}

void Sim::applyControlSettings(const ControlSettings& cs) {
    if (car_) car_->config.dodgeDeadzone = clampf(cs.dodgeDeadzone, 0, 0.95f);
}

// ------------------------------------------------------------ aim trainer

void Sim::startAimTrainer(const AimSettings& as) {
    if (!arena_ || !car_ || !arena_->ball) return;

    // The three built-in modes are mutually exclusive.
    if (air_.active) stopAirDribble();
    if (cc_.active) stopCarControlTrainer();

    // The aim panel only exists on the default arena: a loaded map owns the
    // collision and the player's route.
    if (mapLoaded_) unloadMap();

    removeAimPanelCollision();
    aim_.active = true;
    aim_.streak = 0;
    aim_.best = 0;
    aim_.attempts = 0;
    aim_.hits = 0;
    aim_.lastResult = 0;
    aim_.lastResultAge = 0;
    aim_.resultDelay = 0;
    aim_.boardCenter = V3(0, kAimPanelFrontY, kAimBoardCenterZ);
    aim_.boardHalfW = kAimBoardHalfW;
    aim_.boardHalfH = kAimBoardHalfH;
    aim_.targetHalf = kAimTargetHalf *
                      clampf(as.targetSize, kAimTargetSizeMin,
                             kAimTargetSizeMax) / 100.0f;
    aim_.ballSpawn = V3(
        0, kAimBallY,
        RLConst::BALL_REST_Z +
            clampf(as.spawnHeight, 0.0f, kAimMaxSpawnHeight));

    spawnAimTarget();
    addAimPanelCollision();
    beginAimAttempt(false);
}

void Sim::applyAimSettings(const AimSettings& as) {
    if (!aim_.active || !car_ || !arena_ || !arena_->ball) return;

    const float targetHalf = kAimTargetHalf *
                             clampf(as.targetSize, kAimTargetSizeMin,
                                    kAimTargetSizeMax) / 100.0f;
    if (targetHalf != aim_.targetHalf) {
        aim_.targetHalf = targetHalf;
        // Keep the current target inside the panel when it grows.
        const float xMax = std::max(0.0f, kAimBoardHalfW - targetHalf - kAimPad);
        const float zMin = targetHalf + kAimPad;
        const float zMax = std::max(zMin, 2.0f * kAimBoardHalfH -
                                             targetHalf - kAimPad);
        aim_.targetCenter.x = clampf(aim_.targetCenter.x, -xMax, xMax);
        aim_.targetCenter.z = clampf(aim_.targetCenter.z, zMin, zMax);
    }

    const float spawnZ = RLConst::BALL_REST_Z +
                         clampf(as.spawnHeight, 0.0f, kAimMaxSpawnHeight);
    if (std::fabs(spawnZ - aim_.ballSpawn.z) > 0.001f) {
        aim_.ballSpawn.z = spawnZ;
        if (aim_.phase == 0) beginAimAttempt(false);
    }
}

void Sim::stopAimTrainer() {
    if (!aim_.active && !aimPanelRB_) return;
    removeAimPanelCollision();
    aim_.active = false;
    aim_.phase = 0;
    aim_.lastResult = 0;
    aim_.resultDelay = 0;
    if (car_) resetShot(0);
}

void Sim::spawnAimTarget() {
    const float xMax = std::max(0.0f, kAimBoardHalfW - aim_.targetHalf - kAimPad);
    const float zMin = aim_.targetHalf + kAimPad;
    const float zMax = std::max(zMin, 2.0f * kAimBoardHalfH -
                                         aim_.targetHalf - kAimPad);
    std::uniform_real_distribution<float> xr(-xMax, xMax);
    std::uniform_real_distribution<float> zr(zMin, zMax);

    // Avoid dropping the next target almost exactly on top of the old one:
    // it is hard to tell a new attempt started when the square barely moved.
    V3 next;
    for (int tries = 0; tries < 8; tries++) {
        next = V3(xr(aimRng_), kAimPanelFrontY, zr(aimRng_));
        const float dx = next.x - aim_.targetCenter.x;
        const float dz = next.z - aim_.targetCenter.z;
        if (aim_.targetHalf <= 0.0f || dx * dx + dz * dz > 300.0f * 300.0f) break;
    }
    aim_.targetCenter = next;
}

void Sim::beginAimAttempt(bool newTarget) {
    if (!arena_ || !car_ || !arena_->ball) return;
    if (newTarget) spawnAimTarget();

    aim_.phase = 0;
    aim_.lastResult = 0;
    aim_.lastResultAge = 0;
    aim_.resultDelay = 0;
    aimShotTime_ = 0;
    aimRestTime_ = 0;

    // Car: pitch centre, a little ahead of the field midpoint, facing the panel.
    CarState s = car_->GetState();
    s.pos = toVec(V3(0, kAimCarY, RLConst::CAR_SPAWN_REST_Z));
    s.rotMat = Angle(0.5f * (float)M_PI, 0, 0).ToRotMat();
    s.vel = Vec(0, 0, 0);
    s.angVel = Vec(0, 0, 0);
    s.flipRelTorque = Vec(0, 0, 0);
    s.isOnGround = true;
    s.hasJumped = false;
    s.hasDoubleJumped = false;
    s.hasFlipped = false;
    s.isFlipping = false;
    s.isJumping = false;
    s.isAutoFlipping = false;
    s.autoFlipTimer = 0;
    s.jumpTime = 0;
    s.flipTime = 0;
    s.airTime = 0;
    s.airTimeSinceJump = 0;
    s.boost = 100;
    s.isBoosting = false;
    s.boostingTime = 0;
    s.isDemoed = false;
    s.isSupersonic = false;
    s.supersonicTime = 0;
    s.handbrakeVal = 0;
    s.worldContact.hasContact = true;
    s.worldContact.contactNormal = Vec(0, 0, 1);
    car_->SetState(s);
    car_->controls = CarControls();

    // Ball: a clean drop from just under the ceiling at pitch centre.
    BallState bs;
    bs.pos = toVec(aim_.ballSpawn);
    bs.rotMat = RotMat::GetIdentity();
    // A tiny downward velocity both makes this a genuine drop and wakes the
    // rigid body: SetState() only activates a ball whose velocity is nonzero.
    bs.vel = Vec(0, 0, -1.0f);
    bs.angVel = Vec(0, 0, 0);
    arena_->ball->SetState(bs);
    arena_->ball->_rigidBody.activate();

    prevCar_ = curCar_ = car_->GetState();
    prevBall_ = curBall_ = arena_->ball->GetState();
    accum_ = 0;
    lastSurfaceTick_ = ticksSimulated;
    lastHitTick_ = ~0ULL;
    ballHitAge_ = 999.0f;
    flipResetHeld_ = false;
    flipResetAge_ = 0;
    if (onAimAttemptStart) onAimAttemptStart();
}

void Sim::resetAimAttempt(bool newTarget) {
    if (!aim_.active) return;
    // Abandoning a shot mid-flight is not a hit. Keep the trainer honest:
    // it breaks the streak just like a shot that resolves as a miss.
    if (aim_.phase == 1) aim_.streak = 0;
    beginAimAttempt(newTarget);
}

void Sim::updateAimTrainer(bool carHitThisTick) {
    if (!aim_.active) return;

    if (aim_.phase == 2) {
        aim_.lastResultAge += tickDt;
        aim_.resultDelay -= tickDt;
        if (aim_.resultDelay <= 0.0f)
            beginAimAttempt(aim_.lastResult > 0);  // hit -> new target, miss -> retake
        return;
    }

    if (aim_.phase == 0) {
        // The drop itself does not count: the attempt only starts when the
        // car actually touches the ball.
        if (carHitThisTick) {
            aim_.phase = 1;
            aim_.attempts++;
            aimShotTime_ = 0;
            aimRestTime_ = 0;
        }
        return;
    }

    // ---- shot in flight
    aimShotTime_ += tickDt;

    const float R = ballR_;
    const float curFront = curBall_.pos.y + R;
    const float pX = curBall_.pos.x;
    const float pZ = curBall_.pos.z;

    // Panel contact: the ball was travelling toward +Y and is now touching
    // the panel's front face. The panel is solid (see addAimPanelCollision),
    // so Bullet has already stopped it there.
    if (prevBall_.vel.y > 40.0f && curFront >= kAimPanelFrontY - 6.0f &&
        std::fabs(pX) <= kAimBoardHalfW + R &&
        pZ >= -R && pZ <= 2.0f * kAimBoardHalfH + R) {
        const bool hit = std::fabs(pX - aim_.targetCenter.x) <= aim_.targetHalf &&
                         std::fabs(pZ - aim_.targetCenter.z) <= aim_.targetHalf;
        resolveAimShot(hit);
        return;
    }

    // Anything that reaches the back wall (including the goal mouth) or a
    // side/ceiling plane without crossing the target is a miss.
    if (curBall_.pos.y + R >= kShellHalfY - 6.0f ||
        std::fabs(curBall_.pos.x) + R >= kShellHalfX - 6.0f ||
        curBall_.pos.z + R >= kShellCeilZ - 6.0f) {
        resolveAimShot(false);
        return;
    }

    // A shot that stops short, or simply takes far too long, is a miss.
    if (curBall_.vel.Length() < kAimRestSpeed)
        aimRestTime_ += tickDt;
    else
        aimRestTime_ = 0.0f;
    if (aimRestTime_ > kAimRestTime || aimShotTime_ > kAimShotTimeout)
        resolveAimShot(false);
}

void Sim::resolveAimShot(bool hit) {
    if (!aim_.active || aim_.phase != 1) return;
    aim_.phase = 2;
    aim_.lastResult = hit ? 1 : -1;
    aim_.lastResultAge = 0;
    if (hit) {
        aim_.streak++;
        aim_.hits++;
        if (aim_.streak > aim_.best) aim_.best = aim_.streak;
        aim_.resultDelay = kAimHitPause;
    } else {
        aim_.streak = 0;
        aim_.resultDelay = kAimMissPause;
    }
}

void Sim::addAimPanelCollision() {
    if (!arena_ || aimPanelRB_) return;
    const float uuToBt = 1.0f / 50.0f;
    aimPanelShape_ = new btBoxShape(btVector3(kAimBoardHalfW * uuToBt,
                                              kAimPanelHalfT * uuToBt,
                                              kAimBoardHalfH * uuToBt));
    aimPanelRB_ = arena_->_AddStaticCollisionShape(
        aimPanelShape_,
        btVector3(0, kAimPanelCenterY * uuToBt, kAimBoardCenterZ * uuToBt),
        kAimPanelGroup, /*mask=*/-1);
}

void Sim::removeAimPanelCollision() {
    if (aimPanelRB_) {
        if (arena_) {
            arena_->_bulletWorld.removeRigidBody(aimPanelRB_);
            std::vector<btRigidBody*>& owned = arena_->_worldCollisionRBs;
            owned.erase(std::remove(owned.begin(), owned.end(), aimPanelRB_), owned.end());
        }
        delete aimPanelRB_;
        aimPanelRB_ = nullptr;
    }
    delete aimPanelShape_;
    aimPanelShape_ = nullptr;
}

// ---------------------------------------------------- air dribble challenge

void Sim::startAirDribble(const FreeplaySettings& fs) {
    if (!arena_ || !car_ || !arena_->ball) return;

    // The three built-in modes are mutually exclusive, and the challenge needs
    // the default flat arena rather than a custom map's collision.
    if (aim_.active) stopAimTrainer();
    if (cc_.active) stopCarControlTrainer();
    if (mapLoaded_) unloadMap();

    if (!air_.active) {
        enterFlatArena();
        air_.active = true;
    }
    air_.best = 0.0f;
    beginAirAttempt(fs);
}

void Sim::stopAirDribble() {
    if (!air_.active) return;
    air_.active = false;
    air_.phase = 0;
    air_.time = 0.0f;
    air_.best = 0.0f;
    air_.stopReason = 0;
    leaveFlatArena();
    if (car_) resetShot(0);
}

void Sim::restartAirDribble(const FreeplaySettings& fs) {
    if (!air_.active) {
        startAirDribble(fs);
        return;
    }
    beginAirAttempt(fs);
}

void Sim::beginAirAttempt(const FreeplaySettings& fs) {
    if (!arena_ || !car_ || !arena_->ball) return;

    // Car: blue half, facing downfield (+Y), so freeplay's launch direction
    // sends the ball away from us along the pitch.
    const float yaw = 0.5f * (float)M_PI;
    CarState s = car_->GetState();
    s.pos = toVec(V3(0, kAirCarY, RLConst::CAR_SPAWN_REST_Z));
    s.rotMat = Angle(yaw, 0, 0).ToRotMat();
    s.vel = Vec(0, 0, 0);
    s.angVel = Vec(0, 0, 0);
    s.flipRelTorque = Vec(0, 0, 0);
    s.isOnGround = true;
    s.hasJumped = false;
    s.hasDoubleJumped = false;
    s.hasFlipped = false;
    s.isFlipping = false;
    s.isJumping = false;
    s.isAutoFlipping = false;
    s.autoFlipTimer = 0;
    s.jumpTime = 0;
    s.flipTime = 0;
    s.airTime = 0;
    s.airTimeSinceJump = 0;
    s.boost = 100;
    s.isBoosting = false;
    s.boostingTime = 0;
    s.isDemoed = false;
    s.isSupersonic = false;
    s.supersonicTime = 0;
    s.handbrakeVal = 0;
    s.worldContact.hasContact = true;
    s.worldContact.contactNormal = Vec(0, 0, 1);
    car_->SetState(s);
    car_->controls = CarControls();

    // Ball: two car lengths ahead and launched with the freeplay settings.
    const float dirY = kAirCarY < 0.0f ? 1.0f : -1.0f;
    const float ang = clampf(fs.launchAngle, -90.0f, 90.0f) * (float)M_PI / 180.0f;
    const float sp = clampf(fs.launchSpeed, 0.0f, 6000.0f);

    BallState bs;
    bs.pos = toVec(V3(0.0f, kAirCarY + dirY * kAirBallAhead, RLConst::BALL_REST_Z));
    bs.rotMat = RotMat::GetIdentity();
    bs.vel = Vec(0.0f, dirY * std::cos(ang) * sp, std::sin(ang) * sp);
    bs.angVel = Vec(0, 0, 0);
    arena_->ball->SetState(bs);
    arena_->ball->_rigidBody.activate();

    prevCar_ = curCar_ = car_->GetState();
    prevBall_ = curBall_ = arena_->ball->GetState();
    accum_ = 0.0;
    lastSurfaceTick_ = ticksSimulated;
    // A stale hit report from before the launch must not count as the first
    // touch. RocketSim keeps the last hit's tick around, so baseline against
    // it; only a hit recorded after this point starts the clock.
    lastHitTick_ = curCar_.ballHitInfo.isValid
                       ? curCar_.ballHitInfo.tickCountWhenHit
                       : ~0ULL;
    ballHitAge_ = 999.0f;
    flipResetHeld_ = false;
    flipResetAge_ = 0.0f;

    air_.phase = 0;
    air_.time = 0.0f;
    air_.stopReason = 0;
}

void Sim::updateAirDribble(bool carHitThisTick) {
    if (!air_.active) return;

    auto finish = [&](int reason) {
        air_.phase = 2;
        air_.stopReason = reason;
        if (air_.time > air_.best) air_.best = air_.time;
    };

    if (air_.phase == 0) {
        // Only an actual car-ball touch starts the run; the launch itself
        // does not count.
        if (carHitThisTick) {
            air_.phase = 1;
            air_.time = 0.0f;
        }
        return;
    }

    if (air_.phase != 1) return;

    air_.time += tickDt;

    // The floor is the only surface left in the flat arena.
    if (curBall_.pos.z <= ballR_ + kAirGroundMargin) {
        finish(1);
        return;
    }

    // Mid-air touches keep the run alive; touching the ball from the ground
    // ends it.
    if (carHitThisTick && curCar_.isOnGround) finish(2);
}

void Sim::enterFlatArena() {
    if (!arena_ || !flatRemovedRBs_.empty()) return;

    // Keep only the flat floor plane (normal +Z) and remove the soccar hull:
    // collision meshes, ceiling, side walls, ramps, goals and net geometry.
    for (btRigidBody* rb : arena_->_worldCollisionRBs) {
        auto* plane = dynamic_cast<btStaticPlaneShape*>(rb->getCollisionShape());
        if (plane && plane->getPlaneNormal().z() > 0.99f) continue;
        arena_->_bulletWorld.removeRigidBody(rb);
        flatRemovedRBs_.push_back(rb);
    }
}

void Sim::leaveFlatArena() {
    if (!arena_) {
        flatRemovedRBs_.clear();
        return;
    }
    for (btRigidBody* rb : flatRemovedRBs_)
        arena_->_bulletWorld.addRigidBody(rb);
    flatRemovedRBs_.clear();
}

// ------------------------------------------------- car control trainer

void Sim::startCarControlTrainer(const CarControlSettings& cs) {
    if (!arena_ || !car_ || !arena_->ball) return;

    // The built-in modes are mutually exclusive and the trainer needs the
    // default arena's empty sky rather than a custom map's collision.
    if (aim_.active) stopAimTrainer();
    if (air_.active) stopAirDribble();
    if (mapLoaded_) unloadMap();

    cc_ = CarControlState();
    cc_.active = true;
    cc_.anchor = V3(0, 0, kCcAnchorZ);
    cc_.repeatFail = cs.repeatFail;
    applyCarControlSettings(cs);
    cc_.round = 1;
    cc_.passed = 0;
    cc_.attempts = 0;
    cc_.scoreSum = 0;
    cc_.bestScore = 0;
    cc_.lastScore = 0;
    cc_.lastAngle = 0;
    cc_.lastResult = 0;
    cc_.lastPass = false;
    cc_.phase = 0;

    placeCarControlCar();
    spawnCarControlTarget();
    beginCarControlAttempt(false);
}

void Sim::stopCarControlTrainer() {
    if (!cc_.active) return;
    cc_.active = false;
    cc_.phase = 0;
    if (car_) resetShot(0);
}

void Sim::restartCarControlTrainer(const CarControlSettings& cs) {
    if (cc_.active) {
        cc_.round = 1;
        cc_.passed = 0;
        cc_.attempts = 0;
        cc_.scoreSum = 0;
        cc_.bestScore = 0;
        cc_.lastScore = 0;
        cc_.lastAngle = 0;
        cc_.lastResult = 0;
        cc_.lastPass = false;
        cc_.phase = 0;
        applyCarControlSettings(cs);
        placeCarControlCar();
        spawnCarControlTarget();
        beginCarControlAttempt(false);
    } else {
        startCarControlTrainer(cs);
    }
}

void Sim::applyCarControlSettings(const CarControlSettings& cs) {
    cc_.rounds = std::max(1, std::min(50, cs.rounds));
    cc_.approachSpeed = clampf(cs.approachSpeed, 400.0f, 6000.0f);
    cc_.minPassScore = clampf(cs.minPassScore, 0.0f, 100.0f);
    cc_.repeatFail = cs.repeatFail;
    cc_.darSide = std::max(0, std::min(2, cs.darSide));
    cc_.guidanceMode = std::max(0, std::min(1, cs.guidanceMode));
}

void Sim::placeCarControlCar() {
    if (!car_) return;
    CarState s = car_->GetState();
    s.pos = toVec(cc_.anchor);
    // Face straight downfield (+Y): the fixed trainer camera sits behind this
    // initial nose direction, so the ghosts fly at the screen.
    s.rotMat = Angle(0.5f * (float)M_PI, 0, 0).ToRotMat();
    s.vel = Vec(0, 0, 0);
    s.angVel = Vec(0, 0, 0);
    s.flipRelTorque = Vec(0, 0, 0);
    s.isOnGround = false;
    // No jump state: jump input is suppressed, and hasFlipped would lock pitch
    // torque (RocketSim adds a pitch-lock window after a dodge).
    s.hasJumped = false;
    s.hasDoubleJumped = false;
    s.hasFlipped = false;
    s.isFlipping = false;
    s.isJumping = false;
    s.isAutoFlipping = false;
    s.autoFlipTimer = 0;
    s.jumpTime = 0;
    s.flipTime = 0;
    s.airTime = 0;
    s.airTimeSinceJump = 0;
    s.boost = 100;
    s.isBoosting = false;
    s.boostingTime = 0;
    s.isDemoed = false;
    s.isSupersonic = false;
    s.supersonicTime = 0;
    s.handbrakeVal = 0;
    s.worldContact.hasContact = false;
    car_->SetState(s);
    car_->controls = CarControls();
    prevCar_ = curCar_ = car_->GetState();

    // The soccar ball has no role in this mode; park it at rest on the floor.
    if (arena_ && arena_->ball) {
        BallState bs;
        bs.pos = Vec(0, 0, RLConst::BALL_REST_Z);
        bs.rotMat = RotMat::GetIdentity();
        bs.vel = Vec(0, 0, 0);
        bs.angVel = Vec(0, 0, 0);
        arena_->ball->SetState(bs);
        prevBall_ = curBall_ = arena_->ball->GetState();
    }
    accum_ = 0;
    lastSurfaceTick_ = ticksSimulated;
    lastHitTick_ = ~0ULL;
    ballHitAge_ = 999.0f;
    flipResetHeld_ = false;
    flipResetAge_ = 0.0f;
}

void Sim::holdCarControlCar() {
    if (!car_) return;
    CarState s = car_->GetState();
    s.pos = toVec(cc_.anchor);
    s.vel = Vec(0, 0, 0);
    s.isOnGround = false;
    s.hasJumped = false;
    s.hasDoubleJumped = false;
    s.hasFlipped = false;
    s.isFlipping = false;
    s.isJumping = false;
    s.isAutoFlipping = false;
    s.flipRelTorque = Vec(0, 0, 0);
    s.boost = 100;
    s.worldContact.hasContact = false;
    car_->SetState(s);
}

void Sim::spawnCarControlTarget() {
    // Random orientation over the full attitude range. Retry a few times so a
    // new ghost is not almost the same as the previous one.
    std::uniform_real_distribution<float> yaw(-(float)M_PI, (float)M_PI);
    std::uniform_real_distribution<float> pitch(-0.5f * (float)M_PI,
                                                0.5f * (float)M_PI);
    std::uniform_real_distribution<float> roll(-(float)M_PI, (float)M_PI);

    V3 nf, nr, nu;
    for (int tries = 0; tries < 8; tries++) {
        const RotMat rm = Angle(yaw(ccRng_), pitch(ccRng_), roll(ccRng_)).ToRotMat();
        nf = toV3(rm.forward);
        nr = toV3(rm.right);
        nu = toV3(rm.up);
        if (!cc_.guideValid) break;
        // previous target is still in cc_.target*; reject near-duplicates
        const float dot = clampf(nf.dot(cc_.targetF) + nr.dot(cc_.targetR) +
                                     nu.dot(cc_.targetU),
                                 -1.0f, 3.0f);
        const float deg = std::acos(clampf((dot - 1.0f) * 0.5f, -1.0f, 1.0f)) *
                          180.0f / (float)M_PI;
        if (deg > 20.0f) break;
    }
    cc_.targetF = nf;
    cc_.targetR = nr;
    cc_.targetU = nu;
    cc_.cloneF = nf;
    cc_.cloneR = nr;
    cc_.cloneU = nu;
}

void Sim::beginCarControlAttempt(bool newTarget) {
    if (!cc_.active) return;
    if (newTarget) spawnCarControlTarget();
    cc_.phase = 0;
    cc_.progress = 0;
    cc_.resultDelay = 0;
    cc_.cloneF = cc_.targetF;
    cc_.cloneR = cc_.targetR;
    cc_.cloneU = cc_.targetU;
    cc_.clonePos = cc_.anchor + V3(0, kCcSpawnDistance, 0);
    cc_.guideValid = false;
    updateCarControlGuidance();
}

void Sim::updateCarControlGuidance() {
    V3 axis;
    float angle = 0;
    ccErrorAxisAngle(curCar_.rotMat, cc_.targetF, cc_.targetR, cc_.targetU, axis,
                     angle);
    const float deg = angle * 180.0f / (float)M_PI;
    cc_.liveAngle = deg;
    cc_.liveScore = clampf(100.0f * (1.0f - deg / 180.0f), 0.0f, 100.0f);

    // Error rotation in the car's local frame (x = forward, y = right,
    // z = up). RocketSim's air-control torques: pitch about -right, yaw
    // about up, roll about -forward.
    const V3 f = toV3(curCar_.rotMat.forward);
    const V3 r = toV3(curCar_.rotMat.right);
    const V3 u = toV3(curCar_.rotMat.up);

    float pitch = 0, yaw = 0, roll = 0;
    if (cc_.guidanceMode == 1) {
        // Reactive mode: no DAR suggestion. When the player is holding a DAR
        // key, its roll axis (car forward) carries the roll error; the stick
        // only has to steer that forward axis toward the target's forward
        // axis while the car rolls underneath it. Without a held DAR, fall
        // back to the full orientation error for the stick components.
        if (cc_.darInput != 0) {
            const V3 cross = f.cross(cc_.targetF);
            const float s = cross.len();
            const float c = clampf(f.dot(cc_.targetF), -1.0f, 1.0f);
            const float fwdAngle = std::atan2(s, c);
            const V3 fwdErr =
                (s > 1e-6f ? cross / s : V3(0, 0, 1)) * fwdAngle;
            pitch = clampf(-fwdErr.dot(r) / kCcGuideGain, -1.0f, 1.0f);
            yaw = clampf(fwdErr.dot(u) / kCcGuideGain, -1.0f, 1.0f);
        } else {
            const V3 err = axis * angle;
            pitch = clampf(-err.dot(r) / kCcGuideGain, -1.0f, 1.0f);
            yaw = clampf(err.dot(u) / kCcGuideGain, -1.0f, 1.0f);
        }
        roll = 0.0f;
    } else {
        const V3 err = axis * angle;
        const float ex = err.dot(f), ey = err.dot(r), ez = err.dot(u);
        pitch = clampf(-ey / kCcGuideGain, -1.0f, 1.0f);
        yaw = clampf(ez / kCcGuideGain, -1.0f, 1.0f);
        roll = clampf(-ex / kCcGuideGain, -1.0f, 1.0f);
        // Restrict the DAR hint to one side when the player only uses that key.
        if (cc_.darSide == 1 && roll > 0.0f) roll = 0.0f;   // left only
        if (cc_.darSide == 2 && roll < 0.0f) roll = 0.0f;   // right only
    }

    // Stick overlay convention: +x right, +y down. buildControls maps stick
    // down to positive pitch, so the pitch command is already down-positive.
    float sx = yaw, sy = pitch;
    const float len = std::sqrt(sx * sx + sy * sy);
    if (len > 1.0f) {
        sx /= len;
        sy /= len;
    }
    cc_.guideStickX = sx;
    cc_.guideStickY = sy;
    cc_.guideRoll = roll;
    cc_.guideMagnitude = clampf(len, 0.0f, 1.0f);
    cc_.guideValid = true;
}

void Sim::updateCarControl() {
    if (!cc_.active) return;

    updateCarControlGuidance();

    if (cc_.phase == 0) {
        cc_.progress += tickDt * cc_.approachSpeed / kCcTravelDistance;
        if (cc_.progress >= 1.0f) {
            cc_.progress = 1.0f;
            resolveCarControlAttempt();
        }
    } else if (cc_.phase == 1) {
        cc_.resultDelay -= tickDt;
        if (cc_.resultDelay <= 0.0f) {
            if (cc_.round > cc_.rounds) {
                cc_.phase = 2;   // session complete
            } else {
                const bool retry = !cc_.lastPass && cc_.repeatFail;
                beginCarControlAttempt(!retry);
            }
        }
    }

    const V3 start = cc_.anchor + V3(0, kCcSpawnDistance, 0);
    const V3 end = cc_.anchor + V3(0, kCcContactAhead, 0);
    const float p = clampf(cc_.progress, 0.0f, 1.0f);
    cc_.clonePos = start + (end - start) * p;
}

void Sim::resolveCarControlAttempt() {
    if (!cc_.active || cc_.phase != 0) return;

    V3 axis;
    float angle = 0;
    ccErrorAxisAngle(curCar_.rotMat, cc_.targetF, cc_.targetR, cc_.targetU, axis,
                     angle);
    const float deg = angle * 180.0f / (float)M_PI;
    const float score = clampf(100.0f * (1.0f - deg / 180.0f), 0.0f, 100.0f);

    cc_.attempts++;
    cc_.lastAngle = deg;
    cc_.lastScore = score;
    cc_.lastPass = score >= cc_.minPassScore;
    cc_.lastResult = cc_.lastPass ? 1 : -1;
    cc_.resultDelay = kCcResultPause;
    cc_.scoreSum += score;
    if (score > cc_.bestScore) cc_.bestScore = score;
    if (cc_.lastPass) {
        cc_.passed++;
        cc_.round++;
    } else if (!cc_.repeatFail) {
        cc_.round++;
    }
    cc_.phase = 1;
}
