#pragma once
// Scene renderer: lit pass (arena, car, wheels, ball), blended pass
// (markings, indicators, blob shadows), additive particle pass.

#include "../camera/rl_camera.h"
#include "../fx/particles.h"
#include "../maploader/map_data.h"
#include "assets.h"

struct CarPaint {
    V3 color = V3(1, 1, 1);
    float metallic = 0.0f;   // 0..1
    float roughness = 0.5f;  // 0..1
};

struct RenderParams {
    int width = 1280, height = 720;
    float dt = 1.0f / 60;
    const SimSnapshot* snap = nullptr;
    float steerInput = 0;     // -1..1, for front-wheel visuals
    float fovX = 110.0f * (float)M_PI / 180.0f;  // horizontal FOV (radians)
    bool showBallRing = true;
    bool showShadows = true;
    bool showHitboxes = false;     // outline car/ball physics hitboxes
    bool showFlipReset = true;     // RL's flip reset flash under the car
    float wallOpacity = 1.0f;   // 0..1 shell opacity when camera is outside
    bool flatArena = false;      // air dribble: draw floor/markings only
    bool improvedLighting = false;
    bool grassTexture = false;
    bool semiTransparentFloor = false;
    bool useSkyboxHdri = false;
    bool projectHdriOnArena = false;
    std::string skyboxHdriPath;  // equirectangular image; ignored when empty
    CarPaint carFinish;
    CarPaint carInner;
    const AimTrainerState* aim = nullptr;  // built-in aim trainer panel/target
    // Car control trainer: the incoming ghost car, plus a cue to hide the ball
    // (it plays no part in the mode).
    const CarControlState* carControl = nullptr;
};

class Renderer {
public:
    bool init(const std::string& meshDir, const std::string& modelDir,
              int carBody = 0, bool detailedFennec = true,
              bool detailedBall = true);
    void shutdown();

    // Re-run asset builds after a Garage model change. Custom-map meshes,
    // shaders and hitbox outlines are untouched.
    void rebuildAssets(const std::string& meshDir, const std::string& modelDir,
                       int carBody, bool detailedFennec, bool detailedBall);

    // Hitbox outline geometry (Settings > Graphics > Show Hitboxes).
    // carSize/carOffset: the physics box in car-local uu (RocketSim config);
    // ballRadius: collision radius in uu. Zeroed dims disable the outlines.
    void setHitboxDims(const V3& carSize, const V3& carOffset, float ballRadius);

    // Custom map geometry (Map tab): one VBO per unique mesh, drawn once per
    // placement with that placement's transform. While active the default
    // arena, its shell and its field markings are not drawn at all. Passing
    // null (or an empty map) restores the arena.
    void setMap(const maploader::MapData* data);
    bool hasMap() const { return !mapInst_.empty(); }

    void render(const RLCamera& cam, const RenderParams& p, const ParticleSystem& ps);

    // World -> screen (pixels). Returns false when behind the camera.
    bool project(const V3& world, float& sx, float& sy) const;

    float lastFovX = 110.0f * (float)M_PI / 180.0f;

private:
    enum class LightingMaterial { None, Arena, Grass, Ball, CarPaint };

    void drawLit(const GpuMesh& mesh, const M4& model, int mode, float alpha = 1.0f,
                 const V3& tint = V3(1, 1, 1), bool grassSurface = false,
                 bool improvedLightingSurface = false,
                 LightingMaterial material = LightingMaterial::None,
                 float metallic = -1.0f, float roughness = -1.0f,
                 bool projectHdri = false);
    void drawUnlit(const GpuMesh& mesh, const M4& model, float alphaMul,
                   bool additive, bool textured = false, bool skybox = false);
    // Draw the car body + its four wheels from a frame transform. Used for the
    // player's car and for each incoming car-control ghost (with a tint).
    void drawCar(const M4& model, const V3& tint, const CarPaint& finish,
                 const CarPaint& inner, bool spinWheels, float steer, float dt,
                 float signedSpeed, bool onGround);

    // One drawn instance of custom map geometry: its local -> world transform
    // plus the world AABB that transform produces, for frustum culling.
    struct MapInst {
        M4 xform;
        V3 bmin, bmax;
        uint32_t mesh = 0;
    };
    void buildFrustum();
    bool aabbVisible(const V3& mn, const V3& mx) const;

    GameAssets assets_;
    Shader lit_, unlit_;
    GpuMesh skyboxMesh_;
    Texture2D skyboxTexture_;
    Texture2D reflectionFallback_;
    std::string skyboxImagePath_;
    bool improvedLighting_ = false;
    M4 view_, proj_;
    int w_ = 0, h_ = 0;

    std::vector<GpuMesh> mapMesh_;   // one per MapShape
    std::vector<MapInst> mapInst_;   // one per visible placement
    float mapFar_ = 0;               // far-plane extent needed by the map
    float frustum_[6][4] = {};       // clip-space planes, rebuilt each frame

    GpuMesh particleMesh_;
    GpuMesh hitboxCar_, hitboxBall_;
    GpuMesh aimBoard_, aimTarget_;   // unit quads; scaled/placed per frame
    float wheelSpin_ = 0;
};
