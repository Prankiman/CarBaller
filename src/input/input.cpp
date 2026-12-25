#include "input.h"

#include "RocketSim/src/Sim/CarControls.h"

#include <cstring>

using RocketSim::CarControls;

namespace {
float controllerAxisValue(SDL_GameController* gc, int axis) {
    const float value =
        SDL_GameControllerGetAxis(gc, (SDL_GameControllerAxis)axis) / 32767.0f;
    if (axis == SDL_CONTROLLER_AXIS_TRIGGERLEFT ||
        axis == SDL_CONTROLLER_AXIS_TRIGGERRIGHT)
        return clampf(value, 0.0f, 1.0f);
    return value;
}

float controllerButtonValue(SDL_GameController* gc, int button) {
    const bool pressed =
        SDL_GameControllerGetButton(gc, (SDL_GameControllerButton)button) != 0;
    const SDL_GameControllerButtonBind buttonBind =
        SDL_GameControllerGetBindForButton(gc, (SDL_GameControllerButton)button);
    if (buttonBind.bindType == SDL_CONTROLLER_BINDTYPE_AXIS) {
        for (const int trigger : {SDL_CONTROLLER_AXIS_TRIGGERLEFT,
                                  SDL_CONTROLLER_AXIS_TRIGGERRIGHT}) {
            const SDL_GameControllerButtonBind triggerBind =
                SDL_GameControllerGetBindForAxis(gc, (SDL_GameControllerAxis)trigger);
            if (triggerBind.bindType == SDL_CONTROLLER_BINDTYPE_AXIS &&
                triggerBind.value.axis == buttonBind.value.axis)
                return controllerAxisValue(gc, trigger);
        }
    }
    return pressed ? 1.0f : 0.0f;
}
}  // namespace

void InputSystem::init(SDL_Window* window, const Settings* settings) {
    settings_ = settings;
    binds_ = settings->binds;
    keys_ = SDL_GetKeyboardState(&keysLen_);
    SDL_SetRelativeMouseMode(SDL_FALSE);

    int num = SDL_NumJoysticks();
    for (int i = 0; i < num; i++) openController(i);
}

void InputSystem::shutdown() {
    for (auto* c : controllers_) SDL_GameControllerClose(c);
    controllers_.clear();
}

void InputSystem::openController(int deviceIndex) {
    if (!SDL_IsGameController(deviceIndex)) return;
    SDL_GameController* gc = SDL_GameControllerOpen(deviceIndex);
    if (gc && std::find(controllers_.begin(), controllers_.end(), gc) == controllers_.end())
        controllers_.push_back(gc);
}

std::string InputSystem::controllerName() const {
    if (controllers_.empty()) return "";
    const char* n = SDL_GameControllerName(controllers_[0]);
    return n ? n : "";
}

// ---------------------------------------------------------------- events

void InputSystem::handleEvent(const SDL_Event& e) {
    switch (e.type) {
        case SDL_MOUSEMOTION:
            if (!capture_) {
                mouseDX_ += (float)e.motion.xrel;
                mouseDY_ += (float)e.motion.yrel;
            }
            break;

        case SDL_CONTROLLERDEVICEADDED:
            openController(e.cdevice.which);
            break;

        case SDL_CONTROLLERDEVICEREMOVED: {
            SDL_GameController* gc = SDL_GameControllerFromInstanceID(e.cdevice.which);
            auto it = std::find(controllers_.begin(), controllers_.end(), gc);
            if (it != controllers_.end()) {
                SDL_GameControllerClose(*it);
                controllers_.erase(it);
            }
            break;
        }

        default: break;
    }

    if (!capture_) return;

    // Capture next input as a binding
    auto finish = [&](Binding b) {
        if (b.type == BindType::PadAxis) {
            // same axis+direction only (a stick's opposite direction is a
            // distinct binding); never compare against the slot being
            // replaced - that used to abort the capture whenever a trigger
            // was re-bound to itself, leaving the capture stuck.
            BindList& list = binds_.binds[captureAction_];
            for (int i = 0; i < (int)list.size(); i++) {
                if (i == captureSlot_) continue;
                const Binding& x = list[i];
                if (x.type == BindType::PadAxis && x.code == b.code && x.dir == b.dir)
                    return;
            }
        }
        if (captureSlot_ >= 0) {
            BindList& list = binds_.binds[captureAction_];
            if (captureSlot_ < (int)list.size()) {
                list[captureSlot_] = b;
                capture_ = false;
                return;
            }
        }
        binds_.binds[captureAction_].push_back(b);
        capture_ = false;
    };

    if (e.type == SDL_KEYDOWN) {
        if (e.key.keysym.scancode == SDL_SCANCODE_ESCAPE) {
            capture_ = false;
            swallowedEsc_ = true;
            return;
        }
        finish({BindType::Key, e.key.keysym.scancode, 1});
    } else if (e.type == SDL_MOUSEBUTTONDOWN) {
        finish({BindType::Mouse, e.button.button, 1});
    } else if (e.type == SDL_CONTROLLERBUTTONDOWN) {
        SDL_GameController* gc = SDL_GameControllerFromInstanceID(e.cbutton.which);
        if (gc && std::find(controllers_.begin(), controllers_.end(), gc) != controllers_.end())
            finish({BindType::PadBtn, (int)e.cbutton.button, 1});
    } else if (e.type == SDL_CONTROLLERAXISMOTION) {
        SDL_GameController* gc = SDL_GameControllerFromInstanceID(e.caxis.which);
        if (!gc || std::find(controllers_.begin(), controllers_.end(), gc) == controllers_.end()) return;
        const int ax = (int)e.caxis.axis;
        if (ax == SDL_CONTROLLER_AXIS_TRIGGERLEFT || ax == SDL_CONTROLLER_AXIS_TRIGGERRIGHT) {
            if (e.caxis.value > 16000) finish({BindType::PadAxis, ax, 1});
        } else if (ax == SDL_CONTROLLER_AXIS_LEFTX || ax == SDL_CONTROLLER_AXIS_LEFTY ||
                   ax == SDL_CONTROLLER_AXIS_RIGHTX || ax == SDL_CONTROLLER_AXIS_RIGHTY) {
            // stick directions: capture the side the stick was pushed to
            if (e.caxis.value > 16000 || e.caxis.value < -16000)
                finish({BindType::PadAxis, ax, e.caxis.value < 0 ? -1 : 1});
        }
    }
}

void InputSystem::beginCapture(Action a, int slot) {
    capture_ = true;
    captureAction_ = a;
    captureSlot_ = slot;
    mouseDX_ = mouseDY_ = 0;
}

void InputSystem::clearBinding(Action a, int slot) {
    BindList& list = binds_.binds[a];
    if (slot >= 0 && slot < (int)list.size()) list.erase(list.begin() + slot);
}

// ---------------------------------------------------------------- state

void InputSystem::rawParts(Action a, float& kb, float& ax) const {
    const BindList& list = binds_.get(a);
    kb = 0;
    ax = 0;
    for (const Binding& b : list) {
        switch (b.type) {
            case BindType::Key:
                if (keys_ && b.code < keysLen_ && keys_[b.code]) kb = 1.0f;
                break;
            case BindType::Mouse:
                if (b.code >= 0 && b.code < 8 && mouseDown_[b.code]) kb = 1.0f;
                break;
            case BindType::PadBtn:
                for (auto* gc : controllers_)
                    kb = std::max(kb, controllerButtonValue(gc, b.code));
                break;
            case BindType::PadAxis: {
                const int axis = b.code;
                const bool isStick =
                    axis == SDL_CONTROLLER_AXIS_LEFTX || axis == SDL_CONTROLLER_AXIS_LEFTY ||
                    axis == SDL_CONTROLLER_AXIS_RIGHTX || axis == SDL_CONTROLLER_AXIS_RIGHTY;
                for (auto* gc : controllers_) {
                    const float raw = controllerAxisValue(gc, axis);
                    float v;
                    if (isStick) {
                        // sticks get the per-axis deadzone, then resolve toward
                        // the captured direction (b.dir) - triggers stay raw
                        float ox, oy;
                        applyDeadzone(raw, 0.0f, ox, oy);
                        v = ox * (float)b.dir;
                    } else {
                        v = raw * (float)b.dir;
                    }
                    if (v > ax) ax = v;   // signed: opposite push reads negative
                }
                break;
            }
        }
    }
}

float InputSystem::actionRaw(Action a) const {
    float kb, ax;
    rawParts(a, kb, ax);

    // Safety net for Pause/menu: an empty bind list would leave the player
    // with no way to open the menu at all (they would have to quit and edit
    // settings.json by hand), so an unbound Pause still reads Escape - the
    // key the defaults use anyway. This is a *state* read, so it covers a
    // bind cleared mid-session too, not just a bad file on disk. Capture
    // cancels on Escape and swallows it (see handleEvent), so re-binding
    // Pause to something else is never fought by this.
    if (a == Action::Pause && binds_.get(a).empty() && keys_ &&
        keysLen_ > SDL_SCANCODE_ESCAPE && keys_[SDL_SCANCODE_ESCAPE])
        return 1.0f;

    return std::max(kb, ax);   // negatives (wrong-way stick) never count as held
}

bool InputSystem::axisBound(int axis) const {
    for (int i = 0; i < (int)Action::COUNT_; i++)
        for (const Binding& b : binds_.get(Action(i)))
            if (b.type == BindType::PadAxis && b.code == axis) return true;
    return false;
}

float applyDeadzoneShape(float dz, int shape, float x, float y, float& ox,
                         float& oy) {
    // CIRCLE (RL's radial shape): everything inside the radius is neutral,
    // the rest is rescaled along its own ray. Direction survives untouched
    // and the output is capped at magnitude 1, so a diagonal can never
    // outrun a straight push - which is exactly the complaint against it
    // ("circle deadzone has limited diagonal speeds").
    if (shape == DeadzoneCircle) {
        const float l = std::sqrt(x * x + y * y);
        if (l <= dz) { ox = oy = 0; return 0; }
        const float nl = clampf((l - dz) / (1.0f - dz), 0.0f, 1.0f);
        ox = x / l * nl;
        oy = y / l * nl;
        return nl;
    }

    // CROSS (RL's default): a circular input boundary with RL's inner cross.
    // Each axis is deadzoned on its own first, so a component sitting inside
    // the deadzone snaps away and the input reads as a pure cardinal push -
    // the plus-shaped "semi deadzone" (the same cross the old math drew).
    // Whatever survives is then rescaled along its own ray, so the outer
    // boundary stays circular: direction is kept and the output is capped at
    // magnitude 1, meaning diagonals never outrun straight pushes.
    if (shape == DeadzoneCross) {
        const float cx = std::fabs(x) <= dz ? 0.0f : x;
        const float cy = std::fabs(y) <= dz ? 0.0f : y;
        const float l = std::sqrt(cx * cx + cy * cy);
        if (l <= 0.0f) { ox = oy = 0; return 0; }
        const float nl = clampf((l - dz) / (1.0f - dz), 0.0f, 1.0f);
        ox = cx / l * nl;
        oy = cy / l * nl;
        return nl;
    }

    // SQUARE: each axis is deadzoned and rescaled on its own, so the input is
    // stretched out towards the square's corners - a half-tilted diagonal
    // keeps climbing until both axes reach full throw. Diagonals therefore hit
    // the same full magnitude as straight pushes. (This is the math Cross used
    // to have; the neutral/snap region is the plus shape drawn in the menu.)
    auto dz1 = [&](float v) {
        float a = std::fabs(v);
        if (a <= dz) return 0.0f;
        float n = (a - dz) / (1.0f - dz);
        return std::copysign(std::min(n, 1.0f), v);
    };
    ox = dz1(x);
    oy = dz1(y);
    return std::sqrt(ox * ox + oy * oy);
}

float InputSystem::applyDeadzone(float x, float y, float& ox, float& oy) const {
    const float dz = settings_ ? settings_->ctrl.deadzone : 0.1f;
    const int shape = settings_ ? settings_->ctrl.deadzoneShape : DeadzoneCross;
    return applyDeadzoneShape(dz, shape, x, y, ox, oy);
}

void InputSystem::update() {
    SDL_GameControllerUpdate();
    std::memcpy(prevValue_, value_, sizeof(value_));

    Uint32 mouseState = SDL_GetMouseState(nullptr, nullptr);
    // Indexed by SDL button number (1=left, 2=middle, 3=right, 4/5=X1/X2) so
    // it matches BindType::Mouse codes from capture (e.button.button) and
    // describe(). Index 0 stays unused.
    for (int b = 1; b < 8; b++) mouseDown_[b] = (mouseState & SDL_BUTTON(b)) != 0;

    for (int i = 0; i < int(Action::COUNT_); i++) {
        float v = actionRaw(Action(i));
        value_[i] = clampf(v, 0, 1);
    }
}

bool InputSystem::pressed(Action a) const {
    int i = int(a);
    return value_[i] > 0.5f && prevValue_[i] <= 0.5f;
}
bool InputSystem::held(Action a) const { return value_[int(a)] > 0.5f; }
float InputSystem::value(Action a) const { return value_[int(a)]; }

void InputSystem::leftStick(float& x, float& y) const {
    float sx = 0, sy = 0;
    rawLeftStick(sx, sy);
    applyDeadzone(sx, sy, x, y);
}

void InputSystem::rawLeftStick(float& x, float& y) const {
    float sx = 0, sy = 0;
    for (auto* gc : controllers_) {
        float ax = SDL_GameControllerGetAxis(gc, SDL_CONTROLLER_AXIS_LEFTX) / 32767.0f;
        float ay = SDL_GameControllerGetAxis(gc, SDL_CONTROLLER_AXIS_LEFTY) / 32767.0f;
        if (std::fabs(ax) > std::fabs(sx)) sx = ax;
        if (std::fabs(ay) > std::fabs(sy)) sy = ay;
    }
    x = sx;
    y = sy;
}

void InputSystem::rawTrigger(float& rt, float& lt) const {
    rt = lt = 0;
    for (auto* gc : controllers_) {
        const float r = controllerAxisValue(gc, SDL_CONTROLLER_AXIS_TRIGGERRIGHT);
        const float l = controllerAxisValue(gc, SDL_CONTROLLER_AXIS_TRIGGERLEFT);
        if (r > rt) rt = r;
        if (l > lt) lt = l;
    }
}

void InputSystem::swivel(float& x, float& y, bool& mouseInput, bool& otherInput) {
    x = 0;
    y = 0;
    mouseInput = false;
    otherInput = false;
    // right stick
    float sx = 0, sy = 0;
    for (auto* gc : controllers_) {
        float ax = SDL_GameControllerGetAxis(gc, SDL_CONTROLLER_AXIS_RIGHTX) / 32767.0f;
        float ay = SDL_GameControllerGetAxis(gc, SDL_CONTROLLER_AXIS_RIGHTY) / 32767.0f;
        if (std::fabs(ax) > std::fabs(sx)) sx = ax;
        if (std::fabs(ay) > std::fabs(sy)) sy = ay;
    }
    float dx, dy;
    applyDeadzone(sx, sy, dx, dy);
    // right stick is hardcoded swivel unless a binding claimed its axes
    if (!axisBound(SDL_CONTROLLER_AXIS_RIGHTX)) {
        x += dx;
        otherInput |= std::fabs(dx) > 1e-3f;
    }
    if (!axisBound(SDL_CONTROLLER_AXIS_RIGHTY)) {
        y += -dy;   // stick up (+) = look up
        otherInput |= std::fabs(dy) > 1e-3f;
    }

    // keys
    const float keyX = value_[int(Action::SwivelRight)] - value_[int(Action::SwivelLeft)];
    const float keyY = value_[int(Action::SwivelUp)] - value_[int(Action::SwivelDown)];
    x += keyX;
    y += keyY;
    otherInput |= std::fabs(keyX) > 1e-3f || std::fabs(keyY) > 1e-3f;

    // mouse (consumed); mouseSens 1..100 (RL range), 10 == 0.016 rad/px
    if (settings_ && settings_->cam.mouseSwivel) {
        x += clampf(mouseDX_, -80, 80) * 0.0016f * settings_->cam.mouseSens;
        y += clampf(-mouseDY_, -80, 80) * 0.0016f * settings_->cam.mouseSens;
        mouseInput = mouseDX_ != 0.0f || mouseDY_ != 0.0f;
    }
    mouseDX_ = mouseDY_ = 0;
    x = clampf(x, -1, 1);
    y = clampf(y, -1, 1);
}

float InputSystem::steerCommand() const {
    const ControlSettings& cs = settings_->ctrl;
    float kbR, axR, kbL, axL;
    rawParts(Action::SteerRight, kbR, axR);
    rawParts(Action::SteerLeft, kbL, axL);
    float sx, sy;
    leftStick(sx, sy);                      // sy unused here
    if (axisBound(SDL_CONTROLLER_AXIS_LEFTX)) sx = 0;   // stick claimed by a binding
    return clampf((kbR - kbL) + (axR - axL + sx) * cs.steerSens, -1, 1);
}

void InputSystem::buildControls(RocketSim::CarControls& out) const {
    const ControlSettings& cs = settings_->ctrl;

    // Left stick (deadzoned): hardcoded fallback, suppressed per axis when a
    // binding has claimed it - the binding's directions take over that axis.
    float sx, sy;
    leftStick(sx, sy);  // x right, y down
    if (axisBound(SDL_CONTROLLER_AXIS_LEFTX)) sx = 0;
    if (axisBound(SDL_CONTROLLER_AXIS_LEFTY)) sy = 0;

    float kbR, axR, kbL, axL;
    rawParts(Action::PitchUp, kbR, axR);
    rawParts(Action::PitchDown, kbL, axL);
    const float pitchKey = kbR - kbL, pitchAx = axR - axL;
    rawParts(Action::YawRight, kbR, axR);
    rawParts(Action::YawLeft, kbL, axL);
    const float yawKey = kbR - kbL, yawAx = axR - axL;
    rawParts(Action::AirRollRight, kbR, axR);
    rawParts(Action::AirRollLeft, kbL, axL);
    const float rollDir = (kbR - kbL) + (axR - axL);

    const bool airRollFree = held(Action::AirRollFree);

    out.steer = steerCommand();
    // SDL stick down (+y) = pulled back = nose UP = positive pitch (matches
    // RocketSim: pitch<0 dodges forward, so stick-forward => front flip).
    out.pitch = clampf(pitchKey + (pitchAx + sy) * cs.aerialSens, -1, 1);

    if (airRollFree) {
        // free air roll: horizontal input becomes roll, yaw suppressed
        out.yaw = 0;
        out.roll = clampf(rollDir + yawKey + (yawAx + sx) * cs.aerialSens, -1, 1);
    } else {
        out.yaw = clampf(yawKey + (yawAx + sx) * cs.aerialSens, -1, 1);
        out.roll = clampf(rollDir, -1, 1);
    }

    float thr = value_[int(Action::Throttle)];
    float brk = value_[int(Action::Brake)];
    out.throttle = clampf(thr - brk, -1, 1);
    out.jump = value_[int(Action::Jump)] > 0.5f;
    out.boost = value_[int(Action::Boost)] > 0.5f;
    out.handbrake = value_[int(Action::Powerslide)] > 0.5f;
    out.ClampFix();
}

void InputSystem::rumble(float strong, float weak, Uint32 ms) {
    if (!settings_ || !settings_->ctrl.vibration) return;
    for (auto* gc : controllers_)
        SDL_GameControllerRumble(gc, (Uint16)(clampf(strong, 0, 1) * 0xFFFF),
                                 (Uint16)(clampf(weak, 0, 1) * 0xFFFF), ms);
}

std::string InputSystem::describe(const Binding& b) {
    switch (b.type) {
        case BindType::Key: {
            const char* n = SDL_GetScancodeName((SDL_Scancode)b.code);
            return n && *n ? n : "Key?";
        }
        case BindType::Mouse:
            switch (b.code) {
                case 1: return "Mouse L";
                case 2: return "Mouse M";
                case 3: return "Mouse R";
                case 4: return "Mouse X1";
                case 5: return "Mouse X2";
                default: return "Mouse ?";
            }
        case BindType::PadBtn:
            switch ((SDL_GameControllerButton)b.code) {
                case SDL_CONTROLLER_BUTTON_A: return "Pad A";
                case SDL_CONTROLLER_BUTTON_B: return "Pad B";
                case SDL_CONTROLLER_BUTTON_X: return "Pad X";
                case SDL_CONTROLLER_BUTTON_Y: return "Pad Y";
                case SDL_CONTROLLER_BUTTON_BACK: return "Pad Back";
                case SDL_CONTROLLER_BUTTON_START: return "Pad Start";
                case SDL_CONTROLLER_BUTTON_LEFTSHOULDER: return "Pad LB";
                case SDL_CONTROLLER_BUTTON_RIGHTSHOULDER: return "Pad RB";
                case SDL_CONTROLLER_BUTTON_LEFTSTICK: return "Pad LS";
                case SDL_CONTROLLER_BUTTON_RIGHTSTICK: return "Pad RS";
                case SDL_CONTROLLER_BUTTON_DPAD_UP: return "D-Pad Up";
                case SDL_CONTROLLER_BUTTON_DPAD_DOWN: return "D-Pad Down";
                case SDL_CONTROLLER_BUTTON_DPAD_LEFT: return "D-Pad Left";
                case SDL_CONTROLLER_BUTTON_DPAD_RIGHT: return "D-Pad Right";
                default: return "Pad ?";
            }
        case BindType::PadAxis:
            switch (b.code) {
                case SDL_CONTROLLER_AXIS_LEFTX:
                    return b.dir < 0 ? "Pad LS Left" : "Pad LS Right";
                case SDL_CONTROLLER_AXIS_LEFTY:
                    return b.dir < 0 ? "Pad LS Up" : "Pad LS Down";
                case SDL_CONTROLLER_AXIS_RIGHTX:
                    return b.dir < 0 ? "Pad RS Left" : "Pad RS Right";
                case SDL_CONTROLLER_AXIS_RIGHTY:
                    return b.dir < 0 ? "Pad RS Up" : "Pad RS Down";
                case SDL_CONTROLLER_AXIS_TRIGGERRIGHT: return "Pad RT";
                default: return "Pad LT";
            }
    }
    return "?";
}
