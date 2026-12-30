#include "settings.h"

#include "../core/math.h"

#include <nlohmann/json.hpp>
#include <algorithm>
#include <fstream>

using nlohmann::json;

const char* actionName(Action a) {
    switch (a) {
        case Action::Throttle: return "Throttle";
        case Action::Brake: return "Brake / Reverse";
        case Action::SteerLeft: return "Steer Left";
        case Action::SteerRight: return "Steer Right";
        case Action::PitchDown: return "Pitch Down (stick forward)";
        case Action::PitchUp: return "Pitch Up (stick back)";
        case Action::YawLeft: return "Yaw Left (air)";
        case Action::YawRight: return "Yaw Right (air)";
        case Action::AirRollLeft: return "Air Roll Left";
        case Action::AirRollRight: return "Air Roll Right";
        case Action::AirRollFree: return "Air Roll (hold) + Powerslide";
        case Action::Powerslide: return "Powerslide";
        case Action::Boost: return "Boost";
        case Action::Jump: return "Jump";
        case Action::BallCam: return "Ball Cam";
        case Action::SwivelLeft: return "Camera Swivel Left";
        case Action::SwivelRight: return "Camera Swivel Right";
        case Action::SwivelUp: return "Camera Swivel Up";
        case Action::SwivelDown: return "Camera Swivel Down";
        case Action::LaunchBall: return "Launch Ball";
        case Action::Dribble: return "Start Dribble";
        case Action::TakePossession: return "Take Possession";
        case Action::ResetShot: return "Reset Shot";
        case Action::RefillBoost: return "Refill Boost";
        case Action::Pause: return "Pause / Menu";
        case Action::ToggleStats: return "Toggle Stats";
        default: return "?";
    }
}

const char* resetShotPresetName(int i) {
    switch (((i % 6) + 6) % 6) {
        case 0: return "Blue Corner Kickoff";
        case 1: return "Orange Corner Kickoff";
        case 2: return "Midfield (Blue Half)";
        case 3: return "Midfield (Orange Half)";
        case 4: return "Aerial Drop";
        default: return "Blue Goal Line";
    }
}

// RL-flavored default bindings (Liquipedia defaults for KBM + Xbox pad).
Bindings Bindings::defaults() {
    Bindings b;
    using T = BindType;
    auto K = [](int sc) { return Binding{T::Key, sc, 1}; };
    auto M = [](int btn) { return Binding{T::Mouse, btn, 1}; };
    auto P = [](int btn) { return Binding{T::PadBtn, btn, 1}; };

    // SDL scancodes (SDL_SCANCODE_*)
    constexpr int SC_W = 26, SC_A = 4, SC_S = 22, SC_D = 7;
    constexpr int SC_Q = 20, SC_E = 8, SC_SHIFT = 225, SC_SPACE = 44;
    constexpr int SC_B = 5, SC_V = 25, SC_T = 23, SC_R = 21, SC_ESC = 41, SC_F3 = 60; // F3
    constexpr int SC_F = 9;   // Refill Boost
    constexpr int SC_LEFT = 80, SC_RIGHT = 79, SC_UP = 82, SC_DOWN = 81;

    b.set(Action::Throttle, {K(SC_W), Binding{BindType::PadAxis, 5 /*RT*/, 1}});
    b.set(Action::Brake, {K(SC_S), Binding{BindType::PadAxis, 4 /*LT*/, 1}});
    b.set(Action::SteerLeft, {K(SC_A)});
    b.set(Action::SteerRight, {K(SC_D)});
    b.set(Action::PitchDown, {K(SC_W)});   // air: W pitches nose down (RL keyboard)
    b.set(Action::PitchUp, {K(SC_S)});
    b.set(Action::YawLeft, {K(SC_A)});
    b.set(Action::YawRight, {K(SC_D)});
    b.set(Action::AirRollLeft, {K(SC_Q), P(9 /*LB*/)});
    b.set(Action::AirRollRight, {K(SC_E), P(10 /*RB*/)});
    b.set(Action::AirRollFree, {K(SC_SHIFT), P(2 /*X*/)});
    b.set(Action::Powerslide, {K(SC_SHIFT), P(2 /*X*/)});
    b.set(Action::Boost, {M(1 /*LMB*/), P(1 /*B*/)});
    b.set(Action::Jump, {M(3 /*RMB*/), P(0 /*A*/)});
    b.set(Action::BallCam, {K(SC_SPACE), P(3 /*Y*/)});
    b.set(Action::SwivelLeft, {K(SC_LEFT)});
    b.set(Action::SwivelRight, {K(SC_RIGHT)});
    b.set(Action::SwivelUp, {K(SC_UP)});
    b.set(Action::SwivelDown, {K(SC_DOWN)});
    b.set(Action::LaunchBall, {K(SC_B), P(4 /*Back*/)});
    b.set(Action::Dribble, {K(SC_V), P(7 /*LS click*/)});
    b.set(Action::TakePossession, {K(SC_T), P(8 /*RS click*/)});
    b.set(Action::ResetShot, {K(SC_R), P(12 /*D-Pad Down*/)});
    b.set(Action::RefillBoost, {K(SC_F), P(11 /*D-Pad Up*/)});
    b.set(Action::Pause, {K(SC_ESC), P(6 /*Start*/)});
    b.set(Action::ToggleStats, {K(SC_F3)});
    return b;
}

// ------------------------------------------------------------------ (de)serialize

static json bindingToJson(const Binding& b) {
    json j;
    switch (b.type) {
        case BindType::Key: j["t"] = "key"; break;
        case BindType::Mouse: j["t"] = "mouse"; break;
        case BindType::PadBtn: j["t"] = "pad"; break;
        case BindType::PadAxis: j["t"] = "axis"; break;
    }
    j["c"] = b.code;
    j["d"] = b.dir;
    return j;
}

static Binding bindingFromJson(const json& j) {
    Binding b;
    std::string t = j.value("t", "key");
    b.type = t == "mouse" ? BindType::Mouse : t == "pad" ? BindType::PadBtn
           : t == "axis" ? BindType::PadAxis : BindType::Key;
    b.code = j.value("c", 0);
    b.dir = j.value("d", 1);
    return b;
}

bool Settings::save(const std::string& path) const {
    json j;
    j["camera"] = {
        {"fov", cam.fov}, {"distance", cam.distance}, {"height", cam.height},
        {"angle", cam.angle}, {"stiffness", cam.stiffness},
        {"swivelSpeed", cam.swivelSpeed}, {"transitionSpeed", cam.transitionSpeed},
        {"shake", cam.shake}, {"invertSwivel", cam.invertSwivel},
        {"snap", cam.snap},
        {"ballCamToggle", cam.ballCamToggle}, {"ballCamIndicator", cam.ballCamIndicator},
        {"ballArrow", cam.ballArrow}, {"ballFloorProjection", cam.ballFloorProjection},
        {"flipResetIndicator", cam.flipResetIndicator},
        {"mouseSwivel", cam.mouseSwivel}, {"mouseSens", cam.mouseSens},
    };
    j["controls"] = {
        {"steerSens", ctrl.steerSens}, {"aerialSens", ctrl.aerialSens},
        {"deadzone", ctrl.deadzone}, {"dodgeDeadzone", ctrl.dodgeDeadzone},
        {"deadzoneShape", ctrl.deadzoneShape}, {"vibration", ctrl.vibration},
        {"keyboardSteerSmooth", ctrl.keyboardSteerSmooth},
    };
    j["freeplay"] = {
        {"launchSpeed", freeplay.launchSpeed}, {"launchAngle", freeplay.launchAngle},
        {"resetShotPreset", freeplay.resetShotPreset},
        {"gameSpeed", freeplay.gameSpeed}, {"carBody", freeplay.carBody},
        {"detailedFennec", freeplay.detailedFennec},
        {"detailedBall", freeplay.detailedBall},
        {"carFinishColor", freeplay.carFinishColor},
        {"carInnerColor", freeplay.carInnerColor},
        {"carFinishMetallic", freeplay.carFinishMetallic},
        {"carFinishRoughness", freeplay.carFinishRoughness},
        {"carInnerMetallic", freeplay.carInnerMetallic},
        {"carInnerRoughness", freeplay.carInnerRoughness},
        {"unlimitedBoost", freeplay.unlimitedBoost},
        {"refillAmount", freeplay.refillAmount},
    };
    j["aim"] = {
        {"targetSize", aim.targetSize},
        {"spawnHeight", aim.spawnHeight},
    };
    j["graphics"] = {
        {"vsync", gfx.vsync}, {"fpsCap", gfx.fpsCap}, {"msaa", gfx.msaa},
        {"wallOpacity", gfx.wallOpacity}, {"showHitboxes", gfx.showHitboxes},
        {"improvedLighting", gfx.improvedLighting},
        {"grassTexture", gfx.grassTexture},
        {"semiTransparentFloor", gfx.semiTransparentFloor},
        {"contactSparks", gfx.contactSparks},
        {"flipStreaks", gfx.flipStreaks},
        {"useSkyboxHdri", gfx.useSkyboxHdri},
        {"projectHdriOnArena", gfx.projectHdriOnArena},
        {"skyboxHdriPath", gfx.skyboxHdriPath},
    };
    j["sound"] = {
        {"volume", sound.volume},
        {"menu", sound.menu},
        {"boost", sound.boost},
        {"engine", sound.engine},
        {"ballHit", sound.ballHit},
        {"ballSurface", sound.ballSurface},
        {"jump", sound.jump},
        {"flip", sound.flip},
        {"flipReset", sound.flipReset},
        {"supersonic", sound.supersonic},
    };
    j["misc"] = {
        {"stickOverlay", misc.stickOverlay},
        {"stickTrail", misc.stickTrail},
        {"stickOverlaySize", misc.stickOverlaySize},
        {"showFps", misc.showFps},
        {"ballTargetArea", misc.ballTargetArea},
        {"ballTargetY", misc.ballTargetY},
        {"hitMarker", misc.hitMarker},
    };
    j["carControl"] = {
        {"rounds", carControl.rounds},
        {"approachSpeed", carControl.approachSpeed},
        {"minPassScore", carControl.minPassScore},
        {"repeatFail", carControl.repeatFail},
        {"showGuidance", carControl.showGuidance},
        {"darSide", carControl.darSide},
        {"guidanceMode", carControl.guidanceMode},
    };

    json jb;
    for (auto& [a, list] : binds.binds) {
        json arr = json::array();
        for (auto& b : list) arr.push_back(bindingToJson(b));
        jb[actionName(a)] = arr;
    }
    j["bindings"] = jb;

    std::ofstream f(path);
    if (!f) return false;
    f << j.dump(2);
    return true;
}

bool Settings::load(const std::string& path) {
    std::ifstream f(path);
    if (!f) return false;
    json j;
    try {
        f >> j;
    } catch (...) {
        return false;
    }

    if (j.contains("camera")) {
        auto& c = j["camera"];
        cam.fov = c.value("fov", cam.fov);
        cam.distance = c.value("distance", cam.distance);
        cam.height = c.value("height", cam.height);
        cam.angle = c.value("angle", cam.angle);
        cam.stiffness = c.value("stiffness", cam.stiffness);
        cam.swivelSpeed = c.value("swivelSpeed", cam.swivelSpeed);
        cam.transitionSpeed = c.value("transitionSpeed", cam.transitionSpeed);
        cam.shake = c.value("shake", cam.shake);
        cam.invertSwivel = c.value("invertSwivel", cam.invertSwivel);
        cam.snap = c.value("snap", cam.snap);
        cam.ballCamToggle = c.value("ballCamToggle", cam.ballCamToggle);
        cam.ballCamIndicator = c.value("ballCamIndicator", cam.ballCamIndicator);
        cam.ballArrow = c.value("ballArrow", cam.ballArrow);
        cam.ballFloorProjection = c.value("ballFloorProjection", cam.ballFloorProjection);
        cam.flipResetIndicator = c.value("flipResetIndicator", cam.flipResetIndicator);
        cam.mouseSwivel = c.value("mouseSwivel", cam.mouseSwivel);
        cam.mouseSens = c.value("mouseSens", cam.mouseSens);
    }
    if (j.contains("controls")) {
        auto& c = j["controls"];
        ctrl.steerSens = c.value("steerSens", ctrl.steerSens);
        ctrl.aerialSens = c.value("aerialSens", ctrl.aerialSens);
        ctrl.deadzone = c.value("deadzone", ctrl.deadzone);
        ctrl.dodgeDeadzone = c.value("dodgeDeadzone", ctrl.dodgeDeadzone);
        ctrl.deadzoneShape = c.value("deadzoneShape", ctrl.deadzoneShape);
        ctrl.vibration = c.value("vibration", ctrl.vibration);
        ctrl.keyboardSteerSmooth = c.value("keyboardSteerSmooth", ctrl.keyboardSteerSmooth);
    }
    if (j.contains("freeplay")) {
        auto& c = j["freeplay"];
        freeplay.launchSpeed = c.value("launchSpeed", freeplay.launchSpeed);
        freeplay.launchAngle = c.value("launchAngle", freeplay.launchAngle);
        // "takePositionPreset" is the pre-rename key for resetShotPreset.
        freeplay.resetShotPreset =
            c.value("resetShotPreset", c.value("takePositionPreset", freeplay.resetShotPreset));
        freeplay.gameSpeed = c.value("gameSpeed", freeplay.gameSpeed);
        freeplay.carBody = c.value("carBody", freeplay.carBody);
        freeplay.detailedFennec = c.value("detailedFennec", freeplay.detailedFennec);
        freeplay.detailedBall = c.value("detailedBall", freeplay.detailedBall);
        freeplay.carFinishColor =
            c.value("carFinishColor", freeplay.carFinishColor);
        freeplay.carInnerColor =
            c.value("carInnerColor", freeplay.carInnerColor);
        freeplay.carFinishMetallic =
            c.value("carFinishMetallic", freeplay.carFinishMetallic);
        freeplay.carFinishRoughness =
            c.value("carFinishRoughness", freeplay.carFinishRoughness);
        freeplay.carInnerMetallic =
            c.value("carInnerMetallic", freeplay.carInnerMetallic);
        freeplay.carInnerRoughness =
            c.value("carInnerRoughness", freeplay.carInnerRoughness);
        freeplay.unlimitedBoost =
            c.value("unlimitedBoost", freeplay.unlimitedBoost);
        freeplay.refillAmount = c.value("refillAmount", freeplay.refillAmount);
    }
    if (j.contains("aim")) {
        auto& c = j["aim"];
        aim.targetSize = c.value("targetSize", aim.targetSize);
        aim.spawnHeight = c.value("spawnHeight", aim.spawnHeight);
    }
    if (j.contains("graphics")) {
        auto& c = j["graphics"];
        gfx.vsync = c.value("vsync", gfx.vsync);
        gfx.fpsCap = c.value("fpsCap", gfx.fpsCap);
        gfx.msaa = c.value("msaa", gfx.msaa);
        gfx.wallOpacity = c.value("wallOpacity", gfx.wallOpacity);
        gfx.showHitboxes = c.value("showHitboxes", gfx.showHitboxes);
        gfx.improvedLighting = c.value("improvedLighting", gfx.improvedLighting);
        gfx.grassTexture = c.value("grassTexture", gfx.grassTexture);
        gfx.semiTransparentFloor =
            c.value("semiTransparentFloor", gfx.semiTransparentFloor);
        gfx.contactSparks = c.value("contactSparks", gfx.contactSparks);
        gfx.flipStreaks = c.value("flipStreaks", gfx.flipStreaks);
        gfx.useSkyboxHdri = c.value("useSkyboxHdri", gfx.useSkyboxHdri);
        gfx.projectHdriOnArena =
            c.value("projectHdriOnArena", gfx.projectHdriOnArena);
        gfx.skyboxHdriPath = c.value("skyboxHdriPath", gfx.skyboxHdriPath);
        if (gfx.grassTexture) {
            gfx.semiTransparentFloor = false;
            gfx.projectHdriOnArena = false;
        } else if (gfx.semiTransparentFloor) {
            gfx.projectHdriOnArena = false;
        }
    }
    if (j.contains("sound")) {
        auto& c = j["sound"];
        sound.volume = c.value("volume", sound.volume);
        sound.menu = c.value("menu", sound.menu);
        sound.boost = c.value("boost", sound.boost);
        sound.engine = c.value("engine", sound.engine);
        sound.ballHit = c.value("ballHit", sound.ballHit);
        sound.ballSurface = c.value("ballSurface", sound.ballSurface);
        sound.jump = c.value("jump", sound.jump);
        sound.flip = c.value("flip", sound.flip);
        sound.flipReset = c.value("flipReset", sound.flipReset);
        sound.supersonic = c.value("supersonic", sound.supersonic);
    }
    if (j.contains("misc")) {
        auto& c = j["misc"];
        misc.stickOverlay = c.value("stickOverlay", misc.stickOverlay);
        misc.stickTrail = c.value("stickTrail", misc.stickTrail);
        misc.stickOverlaySize = c.value("stickOverlaySize", misc.stickOverlaySize);
        misc.showFps = c.value("showFps", misc.showFps);
        misc.ballTargetArea = c.value("ballTargetArea", misc.ballTargetArea);
        misc.ballTargetY = c.value("ballTargetY", misc.ballTargetY);
        if (misc.ballTargetY < -1.0f) misc.ballTargetY = -1.0f;
        if (misc.ballTargetY > 1.0f) misc.ballTargetY = 1.0f;
        misc.hitMarker = c.value("hitMarker", misc.hitMarker);
        misc.stickTrail = std::max(20, std::min(400, misc.stickTrail));
        misc.stickOverlaySize = std::max(150, std::min(600, misc.stickOverlaySize));
    }
    if (j.contains("carControl")) {
        auto& c = j["carControl"];
        carControl.rounds = c.value("rounds", carControl.rounds);
        carControl.approachSpeed = c.value("approachSpeed", carControl.approachSpeed);
        carControl.minPassScore = c.value("minPassScore", carControl.minPassScore);
        carControl.repeatFail = c.value("repeatFail", carControl.repeatFail);
        carControl.showGuidance = c.value("showGuidance", carControl.showGuidance);
        carControl.darSide = c.value("darSide", carControl.darSide);
        carControl.guidanceMode =
            c.value("guidanceMode", carControl.guidanceMode);
    }
    if (j.contains("bindings")) {
        // binds already starts at the defaults (Settings::binds), so an action
        // the file does not pin down - including one saved as an empty list,
        // e.g. "Pause / Menu": [] - simply keeps its default.
        for (auto& [name, arr] : j["bindings"].items()) {
            // match by display name
            for (int i = 0; i < (int)Action::COUNT_; i++) {
                Action a = (Action)i;
                // "Take Position" was renamed to "Take Possession": accept the
                // old key so existing settings.json files keep their binding.
                bool match = name == actionName(a) ||
                             (a == Action::TakePossession && name == "Take Position");
                if (match) {
                    BindList list;
                    for (auto& bj : arr) list.push_back(bindingFromJson(bj));
                    if (!list.empty()) binds.binds[a] = list;
                }
            }
        }
        // NB: an empty "Pause / Menu" list in the file is skipped above and so
        // keeps its default binds. (InputSystem::actionRaw's Escape fallback
        // still covers a Pause list emptied at runtime by the Bindings tab.)
    }

    // Clamp everything to the ranges shown in the settings UI (RL ranges).
    cam.fov = clampf(cam.fov, 60.0f, 110.0f);
    cam.distance = clampf(cam.distance, 100.0f, 400.0f);
    cam.height = clampf(cam.height, 40.0f, 200.0f);
    cam.angle = clampf(cam.angle, -45.0f, 0.0f);
    cam.stiffness = clampf(cam.stiffness, 0.0f, 1.0f);
    cam.swivelSpeed = clampf(cam.swivelSpeed, 1.0f, 10.0f);
    cam.transitionSpeed = clampf(cam.transitionSpeed, 1.0f, 2.0f);
    cam.mouseSens = clampf(cam.mouseSens, 1.0f, 100.0f);
    // Sensitivities reach down to 0.10 (below RL's 1.00 floor, see settings.h).
    ctrl.steerSens = clampf(ctrl.steerSens, 0.10f, 10.0f);
    ctrl.aerialSens = clampf(ctrl.aerialSens, 0.10f, 10.0f);
    ctrl.deadzone = clampf(ctrl.deadzone, 0.0f, 0.75f);
    ctrl.dodgeDeadzone = clampf(ctrl.dodgeDeadzone, 0.10f, 1.0f);
    ctrl.keyboardSteerSmooth = clampf(ctrl.keyboardSteerSmooth, 0.0f, 0.25f);
    if (ctrl.deadzoneShape < DeadzoneCross || ctrl.deadzoneShape > DeadzoneSquare)
        ctrl.deadzoneShape = DeadzoneCross;
    freeplay.launchSpeed = clampf(freeplay.launchSpeed, 1000.0f, 5000.0f);
    freeplay.launchAngle = clampf(freeplay.launchAngle, -90.0f, 90.0f);
    freeplay.gameSpeed = clampf(freeplay.gameSpeed, 0.0f, 150.0f);
    if (freeplay.carBody < 0 || freeplay.carBody > 1) freeplay.carBody = 0;
    for (float& channel : freeplay.carFinishColor)
        channel = clampf(channel, 0.0f, 1.0f);
    for (float& channel : freeplay.carInnerColor)
        channel = clampf(channel, 0.0f, 1.0f);
    freeplay.carFinishMetallic =
        clampf(freeplay.carFinishMetallic, 0.0f, 1.0f);
    freeplay.carFinishRoughness =
        clampf(freeplay.carFinishRoughness, 0.0f, 1.0f);
    freeplay.carInnerMetallic =
        clampf(freeplay.carInnerMetallic, 0.0f, 1.0f);
    freeplay.carInnerRoughness =
        clampf(freeplay.carInnerRoughness, 0.0f, 1.0f);
    freeplay.refillAmount = clampf(freeplay.refillAmount, 0.0f, 100.0f);
    aim.targetSize =
        clampf(aim.targetSize, kAimTargetSizeMin, kAimTargetSizeMax);
    aim.spawnHeight = clampf(aim.spawnHeight, 0.0f, kAimMaxSpawnHeight);
    gfx.wallOpacity = clampf(gfx.wallOpacity, 0.0f, 1.0f);
    sound.volume = clampf(sound.volume, 0.0f, 1.0f);
    sound.menu = clampf(sound.menu, 0.0f, 1.0f);
    sound.boost = clampf(sound.boost, 0.0f, 1.0f);
    sound.engine = clampf(sound.engine, 0.0f, 1.0f);
    sound.ballHit = clampf(sound.ballHit, 0.0f, 1.0f);
    sound.ballSurface = clampf(sound.ballSurface, 0.0f, 1.0f);
    sound.jump = clampf(sound.jump, 0.0f, 1.0f);
    sound.flip = clampf(sound.flip, 0.0f, 1.0f);
    sound.flipReset = clampf(sound.flipReset, 0.0f, 1.0f);
    sound.supersonic = clampf(sound.supersonic, 0.0f, 1.0f);
    carControl.rounds = std::max(1, std::min(50, carControl.rounds));
    carControl.approachSpeed = clampf(carControl.approachSpeed, 400.0f, 6000.0f);
    carControl.minPassScore = clampf(carControl.minPassScore, 0.0f, 100.0f);
    carControl.darSide = std::max(0, std::min(2, carControl.darSide));
    carControl.guidanceMode = std::max(0, std::min(1, carControl.guidanceMode));

    return true;
}
