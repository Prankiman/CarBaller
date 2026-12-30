#pragma once
// All user-configurable settings + JSON persistence.
// Ranges/defaults mirror Rocket League's settings menus.

#include <string>
#include <vector>
#include <map>
#include <array>

// ---------------------------------------------------------------- bindings

enum class Action {
    Throttle, Brake, SteerLeft, SteerRight,
    PitchDown, PitchUp,          // pitchDown = nose down (stick forward)
    YawLeft, YawRight,
    AirRollLeft, AirRollRight, AirRollFree,
    Powerslide, Boost, Jump, BallCam,
    SwivelLeft, SwivelRight, SwivelUp, SwivelDown,
    LaunchBall, Dribble, TakePossession, ResetShot, RefillBoost,
    Pause, ToggleStats,
    COUNT_
};

const char* actionName(Action a);

// Display names of the Reset Shot presets ("Blue Corner Kickoff", ...);
// index is taken modulo the preset count (6).
const char* resetShotPresetName(int i);

enum class BindType { Key, Mouse, PadBtn, PadAxis };

struct Binding {
    BindType type = BindType::Key;
    int code = 0;   // SDL scancode / mouse button / SDL_GameControllerButton / SDL_GameControllerAxis
    int dir = 1;    // +1/-1 (PadAxis only: trigger direction contribution)
    bool operator==(const Binding& o) const { return type == o.type && code == o.code && dir == o.dir; }
};

using BindList = std::vector<Binding>;

struct Bindings {
    std::map<Action, BindList> binds;

    static Bindings defaults();
    void set(Action a, BindList list) { binds[a] = std::move(list); }
    // NB: was `return binds[a];` which cannot compile in a const method
    // (std::map::operator[] is non-const) and broke every TU including this
    // header. Same behavior, const-correct: missing actions yield an empty list.
    const BindList& get(Action a) const {
        auto it = binds.find(a);
        static const BindList empty;
        return it == binds.end() ? empty : it->second;
    }
};

// ---------------------------------------------------------------- settings

// Ranges/defaults below mirror Rocket League's settings menus:
//   camera + deadzone ranges per Liquipedia's Settings article;
//   distance/stiffness/deadzone defaults per Psyonix patch v1.74 (2020-03-10).
// One deliberate deviation: the two sensitivities go down to 0.10, below RL's
// own 1.00 floor, for finer-than-Rocket-League stick control (keys are not
// scaled by them at all - see InputSystem::steer / toControls).
struct CameraSettings {
    float fov = 110.0f;            // 60..110 (RL), horizontal FOV
    float distance = 270.0f;       // 100..400 (RL; 270 = v1.74 default)
    float height = 100.0f;         // 40..200 (RL)
    float angle = -5.0f;           // -45..0 (reference profile default)
    float stiffness = 0.4f;        // 0..1 (reference profile default)
    float swivelSpeed = 10.0f;     // 1..10 (reference profile default)
    float transitionSpeed = 1.5f;  // 1..2 (reference profile default)
    bool shake = false;            // reference profile default
    bool invertSwivel = true;      // reference profile default
    bool snap = true;              // "Snap Camera to Default" after swivel idle
    bool ballCamToggle = true;     // true=toggle, false=hold ("Hold Ball Camera")
    bool ballCamIndicator = true;
    bool ballArrow = true;         // car->ball arrow while in car cam
    bool ballFloorProjection = true;
    bool flipResetIndicator = true; // RL's flip reset disc under the car
    bool mouseSwivel = true;
    float mouseSens = 10.0f;       // 1..100 (RL); 10 = our 0.016 rad/px scale
};

// Rocket League's "Deadzone Shape": how far the stick has to move before it
// counts, and how the deflection is rescaled once it does. Cross is RL's
// default (ours too). Numbering is fixed by saved configs: 1 has meant
// circle since the option first shipped, so square takes 2.
enum DeadzoneShape {
    DeadzoneCross = 0,    // circular boundary + RL's inner cross (per-axis snap)
    DeadzoneCircle = 1,   // radial: dead circle, direction kept, |out| <= 1
    DeadzoneSquare = 2,   // per-axis deadzone + rescale: diagonals reach the corners
};

struct ControlSettings {
    float steerSens = 1.0f;        // 0.10..10 (RL: 1.00..10; default 1.00)
    float aerialSens = 1.0f;       // 0.10..10 (RL: 1.00..10; default 1.00)
    float deadzone = 0.20f;        // 0..0.75 (RL; 0.20 = v1.74 default)
    float dodgeDeadzone = 0.80f;   // 0.10..1.00 (RL; 0.80 = v1.74 default)
    int deadzoneShape = DeadzoneCross;
    bool vibration = true;         // RL ships with controller vibration ON
    float keyboardSteerSmooth = 0.0f; // 0 = instant digital (RL-like)
};

struct FreeplaySettings {
    float launchSpeed = 2500.0f;   // uu/s
    float launchAngle = 10.0f;     // degrees upward
    int resetShotPreset = 0;       // index into presets
    float gameSpeed = 100.0f;      // 0..150 (%): global simulation speed
    int carBody = 0;               // 0 = Fennec body (Octane hitbox), 1 = Dominus
    bool detailedFennec = true;    // use the local detailed Fennec asset
    bool detailedBall = true;      // use the local ball mesh and atlas UVs
    std::array<float, 3> carFinishColor{1.0f, 1.0f, 1.0f};
    std::array<float, 3> carInnerColor{1.0f, 1.0f, 1.0f};
    float carFinishMetallic = 0.0f;   // 0..1 metallic work-flow for outer paint
    float carFinishRoughness = 0.5f;  // 0..1 (0 = mirror smooth)
    float carInnerMetallic = 0.0f;
    float carInnerRoughness = 0.5f;
    bool unlimitedBoost = true;    // boost never drains while held
    float refillAmount = 100.0f;   // Refill Boost key sets the meter to this (0..100)
};

// Aim trainer customization. Target size is a percentage of the default
// 300x300 uu square. Spawn height is the ball's center above its resting
// height on the floor; the default matches the original ceiling drop
// (soccar center 1944.75 uu - BALL_REST_Z 93.15 uu = 1851.60 uu).
constexpr float kAimTargetSizeMin = 100.0f;
constexpr float kAimTargetSizeMax = 400.0f;
constexpr float kAimMaxSpawnHeight = 1851.6f;
struct AimSettings {
    float targetSize = 100.0f;            // 100..400 (%)
    float spawnHeight = kAimMaxSpawnHeight; // 0 = floor .. max = ceiling drop
};

struct GraphicsSettings {
    bool vsync = true;
    int fpsCap = 0;                // 0 = unlimited
    int msaa = 0;                  // 0/4/8
    float wallOpacity = 0.30f;     // 0..1 walls/ceiling transparency (always on)
    bool showHitboxes = false;     // outline the car/ball physics hitboxes
    bool improvedLighting = false; // five-point arena lighting + reflections
    bool grassTexture = false;     // field texture, normal and height maps
    bool semiTransparentFloor = false; // draw the floor with wall opacity
    bool contactSparks = true;     // sparks burst from the car-ball contact point
    bool flipStreaks = true;       // semi-opaque corner trails during a flip/dodge
    bool useSkyboxHdri = false;    // enable the selected panorama
    bool projectHdriOnArena = false; // project it on arena surfaces instead of as skybox
    std::string skyboxHdriPath;    // equirectangular image (HDR or LDR)
};

struct SoundSettings {
    float volume = 0.7f;        // 0..1 master SFX volume
    // Per-effect mixer levels (0..1), multiplied into each sound's base gain.
    float menu = 1.0f;          // menu clicks / UI blips
    float boost = 1.0f;         // boost flame loop
    float engine = 1.0f;        // engine hum loop
    float ballHit = 1.0f;       // car-vs-ball contact thuds
    float ballSurface = 1.0f;   // ball-vs-floor/wall/ceiling thuds
    float jump = 1.0f;          // ground/double jumps
    float flip = 1.0f;          // flips / dodges
    float flipReset = 1.0f;     // flip-reset earned ping
    float supersonic = 1.0f;    // max-velocity whoosh
};

// TKO-style car-control trainer: the car hangs in mid-air while ghost cars fly
// in from downfield. At contact your orientation is scored against the ghost's.
struct CarControlSettings {
    int rounds = 10;               // scored matches per session (1..50)
    float approachSpeed = 1500.0f; // ghost travel speed in uu/s (400..6000)
    float minPassScore = 80.0f;    // 0..100; orientation match needed to pass
    bool repeatFail = true;        // retry the same orientation until it passes
    bool showGuidance = true;      // recommended stick + DAR overlay
    int darSide = 0;               // 0 = both, 1 = left only, 2 = right only
    int guidanceMode = 0;          // 0 = standard, 1 = reactive stick-only
};

struct MiscSettings {
    bool stickOverlay = false;   // BakkesMod-style left-stick trail overlay
    int stickTrail = 180;        // samples shown (sampled at 120 Hz)
    int stickOverlaySize = 300;  // overlay square size in pixels
    bool showFps = false;        // small frame-rate counter in the top-right
    bool ballTargetArea = false; // hot-pink latitude ring around the ball
    float ballTargetY = 0.0f;    // -1 = south pole, 0 = equator, +1 = north pole
    bool hitMarker = true;       // cross at ball contacts, using ballTargetY
};

struct Settings {
    CameraSettings cam;
    ControlSettings ctrl;
    FreeplaySettings freeplay;
    AimSettings aim;
    GraphicsSettings gfx;
    SoundSettings sound;
    MiscSettings misc;
    CarControlSettings carControl;
    // Defaults, not empty: a first run with no settings.json yet, or a file
    // with no bindings block in it, has to leave the player with working
    // controls - an empty map meant nothing was bound at all, menu included
    // (see InputSystem::actionRaw's Escape fallback). load() overwrites per
    // action from the file and leaves the rest at these.
    Bindings binds = Bindings::defaults();

    bool load(const std::string& path);
    bool save(const std::string& path) const;
};
