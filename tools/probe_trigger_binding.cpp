// Trigger binding probe: verifies that SDL controller trigger axes remain
// analog all the way through InputSystem and into throttle/air-roll controls.
//
// Build:
//   c++ -std=c++20 -O2 -w -I. -Isrc -Ithird_party $(sdl2-config --cflags) \
//       tools/probe_trigger_binding.cpp src/input/input.cpp src/settings/settings.cpp \
//       $(sdl2-config --libs) -o probe_trigger_binding
// Run:
//   SDL_VIDEODRIVER=dummy ./probe_trigger_binding

#include "input/input.h"
#include "RocketSim/src/Sim/CarControls.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace {
int failed = 0;

void check(bool ok, const char* name, float value, float expected) {
    if (!ok) failed++;
    std::printf("%-32s %s  got %.3f, expected %.3f\n",
                name, ok ? "ok" : "FAIL", value, expected);
}
}  // namespace

int main() {
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMECONTROLLER) != 0) {
        std::printf("SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }

    const int deviceIndex =
        SDL_JoystickAttachVirtual(SDL_JOYSTICK_TYPE_GAMECONTROLLER, 6, 2, 0);
    if (deviceIndex < 0) {
        std::printf("SDL_JoystickAttachVirtual failed: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }

    SDL_JoystickGUID guid = SDL_JoystickGetDeviceGUID(deviceIndex);
    char guidText[33] = {};
    SDL_JoystickGetGUIDString(guid, guidText, sizeof(guidText));
    const std::string mapping =
        std::string(guidText) +
        ",CarBaller trigger probe,a:+a4,b:+a5,x:b0,"
        "lefttrigger:a4,righttrigger:a5,"
        "platform:Linux,";
    if (SDL_GameControllerAddMapping(mapping.c_str()) < 0) {
        std::printf("SDL_GameControllerAddMapping failed: %s\n", SDL_GetError());
        SDL_JoystickDetachVirtual(deviceIndex);
        SDL_Quit();
        return 1;
    }

    Settings settings;
    settings.binds.set(Action::Throttle, {
        {BindType::PadBtn, SDL_CONTROLLER_BUTTON_B, 1}});
    settings.binds.set(Action::Brake, {});
    settings.binds.set(Action::AirRollLeft, {
        {BindType::PadBtn, SDL_CONTROLLER_BUTTON_A, 1}});
    settings.binds.set(Action::Jump, {
        {BindType::PadBtn, SDL_CONTROLLER_BUTTON_X, 1}});
    InputSystem input;
    input.init(nullptr, &settings);
    if (!input.hasController()) {
        std::printf("Virtual controller was not opened as a game controller\n");
        input.shutdown();
        SDL_JoystickDetachVirtual(deviceIndex);
        SDL_Quit();
        return 1;
    }

    SDL_GameController* controller = SDL_GameControllerFromInstanceID(
        SDL_JoystickGetDeviceInstanceID(deviceIndex));
    if (!controller) {
        std::printf("Could not retrieve virtual game controller\n");
        input.shutdown();
        SDL_JoystickDetachVirtual(deviceIndex);
        SDL_Quit();
        return 1;
    }

    SDL_Joystick* joystick = SDL_GameControllerGetJoystick(controller);
    SDL_JoystickSetVirtualAxis(joystick, 4, 16384);
    SDL_JoystickSetVirtualAxis(joystick, 5, 8192);
    SDL_JoystickSetVirtualButton(joystick, 0, SDL_PRESSED);
    input.update();
    const float leftTrigger =
        SDL_GameControllerGetAxis(controller, SDL_CONTROLLER_AXIS_TRIGGERLEFT) / 32767.0f;
    const float rightTrigger =
        SDL_GameControllerGetAxis(controller, SDL_CONTROLLER_AXIS_TRIGGERRIGHT) / 32767.0f;

    RocketSim::CarControls controls;
    input.buildControls(controls);
    check(std::fabs(controls.throttle - rightTrigger) < 0.001f,
          "partial RT throttle", controls.throttle, rightTrigger);
    check(std::fabs(controls.roll + leftTrigger) < 0.001f,
          "partial LT air roll", controls.roll, -leftTrigger);
    check(controls.jump, "mapped digital button", controls.jump ? 1.0f : 0.0f, 1.0f);

    input.shutdown();
    SDL_JoystickDetachVirtual(deviceIndex);
    SDL_Quit();
    return failed ? 1 : 0;
}
