#include "app.h"

#include <SDL.h>
#include <GL/glew.h>
#include <imgui.h>
#include <backends/imgui_impl_opengl3.h>
#include <backends/imgui_impl_sdl2.h>
#include <imgui_internal.h>  // ImGui::GetActiveID for the menu click sound

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <cmath>
#include <filesystem>
#include <memory>
#include <thread>
#include <vector>
#include <cstdio>

#include "../audio/audio.h"
#include "../camera/rl_camera.h"
#include "../fx/particles.h"
#include "../input/input.h"
#include "../maploader/map_loader.h"
#include "../render/renderer.h"
#include "../settings/settings.h"
#include "../sim/sim.h"
#include "../ui/hud.h"
#include "../ui/settings_ui.h"

#ifndef CARBALLER_SOURCE_DIR
#define CARBALLER_SOURCE_DIR "."
#endif

namespace {

// One in-flight map parse. The expensive part (package read, mesh / actor /
// collision walk) runs on this thread; the simulation only ever sees the
// finished MapData, so nothing is shared while it is being built.
struct MapJob {
    std::string path;
    std::string name;
    maploader::MapData data;
    std::string error;
    bool ok = false;
    std::atomic<bool> done{false};
    std::thread th;

    ~MapJob() {
        if (th.joinable()) th.join();
    }
};

struct Toast {
    std::string text;
    double until = 0;   // nowSec after which it disappears
    bool error = false; // red instead of neutral
};

// One sampled position for the overlay trail: the stick value AFTER the
// deadzone/shape processing - i.e. what the car actually receives. Square
// reaches the corners; Cross and Circle stay inside radius 1.
struct StickPoint {
    float x = 0, y = 0;     // processed stick, each in [-1,1]; +y = down
    bool dead = true;       // output is neutral (inside the deadzone: green)
};

struct App {
    Settings settings;
    InputSystem input;
    Sim sim;
    RLCamera cam;
    Renderer renderer;
    ParticleSystem particles;
    Audio audio;
    HUD hud;
    SettingsUI settingsUI;

    SDL_Window* window = nullptr;
    SDL_GLContext glctx = nullptr;

    bool menuOpen = false;
    bool statsVisible = false;
    bool camResetPending = true;
    bool needSave = false;
    int lastVsync = -1;
    int activeCarBody = 0;   // Car Body setting the sim/renderer were built for
    bool activeDetailedFennec = true;
    bool activeDetailedBall = true;

    // boost / flip-streak particle accumulators
    float boostAccum = 0;
    float streakAccum = 0;

    // wall-clock seconds (for debouncing hit feedback)
    double nowSec = 0;
    double lastHitFx = -1.0;
    double lastRegionSpark = -1.0;

    // ---- custom maps / built-in aim trainer
    MapTabState mapTab;
    AimTabState aimTab;
    AirTabState airTab;
    CarControlTabState carControlTab;
    uint64_t rendererMapGen = 0;        // Sim::mapGen() the renderer last uploaded
    std::unique_ptr<MapJob> mapJob;     // parse in flight (worker thread)
    std::vector<Toast> toasts;          // top-right status/error messages

    // ---- stick overlay trail (sampled while the overlay is enabled)
    std::vector<StickPoint> stickTrail;
    float stickSampleAccum = 0;
};

// BakkesMod "Joystick Visualization"-style overlay (bakkesplugins #516): a
// square for the stick's full range with a trail of the most recent PROCESSED
// inputs (post deadzone/shape) - small square points joined by thin lines,
// white normally and green while the output is neutral (in the deadzone), the
// newest point drawn larger. Because it is the output, Square shows the
// characteristic diagonal runs out to the corners while Cross (circular with
// an inner cross) and Circle stay inside radius 1.
void drawStickOverlay(const MiscSettings& misc,
                      const std::vector<StickPoint>& trail, int dw, int dh) {
    const float S = float(std::max(150, std::min(600, misc.stickOverlaySize)));
    // Sit above the ball-cam indicator HUD widget (bottom-left, ~70px tall).
    ImGui::SetNextWindowPos(ImVec2(12.0f, float(dh) - 78.0f), ImGuiCond_Always,
                            ImVec2(0.0f, 1.0f));
    ImGui::SetNextWindowBgAlpha(0.0f);
    const ImGuiWindowFlags flags =
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
        ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoInputs |
        ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoBackground;
    if (!ImGui::Begin("##stickoverlay", nullptr, flags)) {
        ImGui::End();
        return;
    }
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));

    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 c(p.x + S * 0.5f, p.y + S * 0.5f);
    const float half = S * 0.5f;

    // Box: barely tinted so it reads on any background, light frame.
    dl->AddRectFilled(p, ImVec2(p.x + S, p.y + S), IM_COL32(10, 12, 16, 70), 2);
    dl->AddRect(p, ImVec2(p.x + S, p.y + S), IM_COL32(190, 195, 210, 190), 2);

    const ImU32 colIn = IM_COL32(235, 238, 248, 235);   // outside deadzone: white
    const ImU32 colDead = IM_COL32(48, 235, 88, 235);   // inside: green
    const float pt = std::max(2.0f, S * 0.012f);        // point half-size

    // SDL reports left-stick Y as down-positive; the screen also grows
    // downward, so the raw y maps straight through (+y down = push down).
    auto toPx = [&](const StickPoint& s) {
        return ImVec2(c.x + s.x * half, c.y + s.y * half);
    };

    // trails: thin lines first, then square points, newest last/largest
    for (size_t i = 1; i < trail.size(); i++) {
        const ImU32 lc = trail[i].dead ? IM_COL32(48, 235, 88, 110)
                                       : IM_COL32(220, 224, 235, 110);
        dl->AddLine(toPx(trail[i - 1]), toPx(trail[i]), lc, 1.0f);
    }
    for (size_t i = 0; i < trail.size(); i++) {
        const bool newest = (i + 1 == trail.size());
        const float s = newest ? pt * 1.8f : pt;
        const ImVec2 q = toPx(trail[i]);
        dl->AddRectFilled(ImVec2(q.x - s, q.y - s), ImVec2(q.x + s, q.y + s),
                          trail[i].dead ? colDead : colIn);
    }

    ImGui::Dummy(ImVec2(S, S));
    ImGui::PopStyleVar();
    ImGui::End();
}

// Top-right notification stack. Failures are what the user most needs to see
// (a bad path otherwise just silently drops them back in the default arena).
void pushToast(App& a, const std::string& text, double seconds = 4.0,
               bool error = false) {
    Toast t;
    t.text = text;
    t.until = a.nowSec + seconds;
    t.error = error;
    a.toasts.push_back(std::move(t));
    // keep the stack small: oldest go first
    while (a.toasts.size() > 5) a.toasts.erase(a.toasts.begin());
}

std::string baseName(const std::string& p) {
    const size_t s = p.find_last_of("/\\");
    return s == std::string::npos ? p : p.substr(s + 1);
}

std::string findMeshDir() {
    const char* candidates[] = {
        "assets/collision_meshes",
        "../assets/collision_meshes",
        CARBALLER_SOURCE_DIR "/assets/collision_meshes",
    };
    for (const char* c : candidates) {
        if (std::filesystem::exists(std::filesystem::path(c) / "soccar"))
            return c;
    }
    return candidates[0];
}

std::string findModelDir() {
    const char* candidates[] = {
        "assets/models",
        "../assets/models",
        CARBALLER_SOURCE_DIR "/assets/models",
    };
    for (const char* c : candidates) {
        if (std::filesystem::exists(std::filesystem::path(c) / "fennec.stl"))
            return c;
    }
    return candidates[0];
}

std::string findSoundDir() {
    const char* candidates[] = {
        "assets/sounds",
        "../assets/sounds",
        CARBALLER_SOURCE_DIR "/assets/sounds",
    };
    for (const char* c : candidates) {
        if (std::filesystem::exists(std::filesystem::path(c) / "boost.wav"))
            return c;
    }
    return candidates[0];
}

void applyGraphics(App& a) {
    int vsync = a.settings.gfx.vsync ? 1 : 0;
    if (vsync != a.lastVsync) {
        SDL_GL_SetSwapInterval(vsync);
        a.lastVsync = vsync;
    }
}

}  // namespace

int runApp(int argc, char** argv) {
    (void)argc;
    (void)argv;

    // Headless validation hook: CARBALLER_DUMP_MAP=<path> prints a report for
    // a package and exits, without opening a window or touching GL.
    if (const char* dumpPath = std::getenv("CARBALLER_DUMP_MAP")) {
        maploader::MapData data;
        std::string err;
        if (!maploader::loadMap(dumpPath, &data, &err)) {
            std::fprintf(stderr, "Loading %s failed: %s\n", dumpPath, err.c_str());
            return 1;
        }
        std::fputs(maploader::describeMap(data).c_str(), stdout);
        return 0;
    }

    // SDL_MAIN_HANDLED: we provide main() ourselves, so tell SDL its video
    // subsystem is free to initialize (required on Windows).
    SDL_SetMainReady();

    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMECONTROLLER | SDL_INIT_HAPTIC) != 0) {
        std::fprintf(stderr, "[app] SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }

    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);

    App a;
    a.settings.load("settings.json");
    if (std::getenv("CARBALLER_START_MENU")) a.menuOpen = true;  // test hook
    if (std::getenv("CARBALLER_START_MAPTAB")) a.settingsUI.selectMapTab = true;
    if (const char* startMap = std::getenv("CARBALLER_START_MAP"))
        a.mapTab.loadRequest = startMap;  // picked up on the first frame
    const bool startAim = std::getenv("CARBALLER_START_AIM") != nullptr;
    const bool startAir = std::getenv("CARBALLER_START_AIR") != nullptr;
    const bool startCarControl =
        std::getenv("CARBALLER_START_CARCONTROL") != nullptr;

    if (a.settings.gfx.msaa > 0) {
        SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 1);
        SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, a.settings.gfx.msaa);
    }

    const bool selfTest = std::getenv("CARBALLER_SELFTEST") != nullptr;
    const bool stShow = std::getenv("CARBALLER_ST_SHOW") != nullptr;

    a.window = SDL_CreateWindow("carballer",
                                SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                1600, 900,
                                SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE |
                                    SDL_WINDOW_ALLOW_HIGHDPI |
                                    (selfTest && !stShow ? SDL_WINDOW_HIDDEN : 0));
    if (!a.window) {
        std::fprintf(stderr, "[app] SDL_CreateWindow failed: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }
    a.glctx = SDL_GL_CreateContext(a.window);
    if (!a.glctx) {
        std::fprintf(stderr, "[app] SDL_GL_CreateContext failed: %s\n", SDL_GetError());
        SDL_DestroyWindow(a.window);
        SDL_Quit();
        return 1;
    }
    SDL_GL_MakeCurrent(a.window, a.glctx);
    SDL_GL_SetSwapInterval(1);
    a.lastVsync = 1;

    glewExperimental = GL_TRUE;
    GLenum glewErr = glewInit();
    (void)glewErr;  // may return GLEW_ERROR_NO_GLX_DISPLAY on some setups; ignore
    glGetError();   // consume spurious error from glewInit
    if (a.settings.gfx.msaa > 0) glEnable(GL_MULTISAMPLE);

    // ---- ImGui
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::StyleColorsDark();
    {
        ImGuiStyle& st = ImGui::GetStyle();
        st.WindowRounding = 6.0f;
        st.FrameRounding = 4.0f;
        st.GrabRounding = 3.0f;
        st.WindowBorderSize = 1.0f;
        st.FramePadding = ImVec2(8, 4);
        st.ItemSpacing = ImVec2(8, 6);
        st.Colors[ImGuiCol_WindowBg] = ImVec4(0.06f, 0.07f, 0.09f, 0.96f);
        st.Colors[ImGuiCol_TitleBgActive] = ImVec4(0.10f, 0.11f, 0.14f, 1.0f);
        st.Colors[ImGuiCol_Button] = ImVec4(0.16f, 0.18f, 0.23f, 1.0f);
        st.Colors[ImGuiCol_ButtonHovered] = ImVec4(0.22f, 0.25f, 0.32f, 1.0f);
        st.Colors[ImGuiCol_SliderGrab] = ImVec4(0.95f, 0.60f, 0.15f, 1.0f);
        st.Colors[ImGuiCol_CheckMark] = ImVec4(0.95f, 0.60f, 0.15f, 1.0f);
        st.Colors[ImGuiCol_TabActive] = ImVec4(0.24f, 0.19f, 0.11f, 1.0f);
    }
    ImGui_ImplSDL2_InitForOpenGL(a.window, a.glctx);
    ImGui_ImplOpenGL3_Init("#version 330 core");

    // ---- input
    a.input.init(a.window, &a.settings);

    // ---- sound: SFX (menu / boost / engine / impacts / jump-flip). Any
    // failure - no device, missing files - degrades to silent no-ops.
    a.audio.init(findSoundDir());
    a.audio.setMasterVolume(a.settings.sound.volume);
    a.audio.setVolumes(a.settings.sound);

    // ---- sim
    std::string meshDir = findMeshDir();
    a.activeCarBody = a.settings.freeplay.carBody;
    a.activeDetailedFennec = a.settings.freeplay.detailedFennec;
    a.activeDetailedBall = a.settings.freeplay.detailedBall;
    if (!a.sim.init(meshDir, a.activeCarBody)) {
        std::fprintf(stderr, "[app] sim init failed (mesh dir: %s)\n", meshDir.c_str());
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplSDL2_Shutdown();
        ImGui::DestroyContext();
        SDL_GL_DeleteContext(a.glctx);
        SDL_DestroyWindow(a.window);
        SDL_Quit();
        return 1;
    }
    a.sim.applyControlSettings(a.settings.ctrl);
    a.sim.applyFreeplaySettings(a.settings.freeplay);

    // ---- renderer
    if (!a.renderer.init(meshDir, findModelDir(), a.activeCarBody,
                         a.activeDetailedFennec, a.activeDetailedBall)) {
        std::fprintf(stderr, "[app] renderer init failed\n");
        a.sim.shutdown();
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplSDL2_Shutdown();
        ImGui::DestroyContext();
        SDL_GL_DeleteContext(a.glctx);
        SDL_DestroyWindow(a.window);
        SDL_Quit();
        return 1;
    }

    // ---- hitbox outline geometry (Settings > Graphics > Show Hitboxes):
    // the exact physics box from the car's RocketSim config, and the
    // ball's collision radius.
    {
        const RocketSim::CarConfig& cfg = a.sim.car()->config;
        a.renderer.setHitboxDims(
            V3(cfg.hitboxSize.x, cfg.hitboxSize.y, cfg.hitboxSize.z),
            V3(cfg.hitboxPosOffset.x, cfg.hitboxPosOffset.y, cfg.hitboxPosOffset.z),
            a.sim.arena()->ball->GetRadius());
    }

    // ---- ball hit feedback
    // RocketSim re-fires the hit callback whenever the ball-car contact
    // manifold re-adds; while the ball rests/bounces on the car that can be
    // tens of events per second (measured up to ~70/s while settling), which
    // sparkles, shakes and buzzes continuously during a dribble. Only genuine
    // hits (notable relative velocity) get feedback, at most ~10/s.
    a.sim.onBallHit = [&a](const BallHitEvent& ev) {
        const bool fresh = a.lastHitFx < 0 || (a.nowSec - a.lastHitFx) >= 0.1;
        const bool strong = ev.strength >= 300.0f;
        const bool strongFx = strong && fresh;
        if (strongFx) {
            a.lastHitFx = a.nowSec;
            a.audio.playBallHit(clampf(ev.strength / 3500.0f, 0.35f, 1.0f));
            if (a.settings.cam.shake)
                a.cam.kickShake(clampf(ev.strength / 6000.0f, 0.05f, 0.9f));
            if (a.settings.ctrl.vibration) {
                float strongRumble = clampf(ev.strength / 3500.0f, 0.15f, 1.0f);
                a.input.rumble(strongRumble, 0.0f, 140);
            }
        }
        if (!a.settings.gfx.contactSparks) return;

        int q = a.settings.gfx.particleQuality;
        // Corners, sides and the flat roof spark even on lighter touches
        // (dribbling/rolling contact), debounced like the strong-hit burst.
        // The sloped windshield/hood part of the roof never sparks.
        if (ev.roofSlope) return;
        const bool region = ev.corner || ev.side || ev.roof;
        if (strongFx) {
            a.particles.spawnContactSparks(ev.contact, ev.strength, q);
        } else if (region) {
            const bool regionFresh = a.lastRegionSpark < 0 ||
                                     (a.nowSec - a.lastRegionSpark) >= 0.1;
            if (regionFresh) {
                a.lastRegionSpark = a.nowSec;
                a.particles.spawnContactSparks(ev.contact,
                                               std::max(ev.strength, 500.0f), q);
            }
        }
    };

    // ---- ball vs arena shell thud (floor/walls/ceiling); the sim skips
    // car hits, those keep their own sparkle/rumble feedback above.
    a.sim.onBallSurfaceHit = [&a](const BallSurfaceHitEvent& ev) {
        a.audio.playBallSurface(clampf(ev.strength / 2500.0f, 0.25f, 1.0f));
    };

    // ---- jump / flip one-shots; the sim fires these on the exact tick the
    // jump or dodge starts (ground jump, double jump and flip are all edges
    // of RocketSim's jump state, flips hit a touch harder).
    a.sim.onCarJump = [&a]() { a.audio.playJump(0.85f); };
    a.sim.onCarFlip = [&a]() { a.audio.playFlip(1.0f); };
    a.sim.onCarFlipReset = [&a]() { a.audio.playFlipReset(1.0f); };

    // ---- supersonic: one-shot on the tick the car first crosses max
    // velocity (RocketSim's isSupersonic rising edge, not a per-frame check,
    // so a sustained burst only plays the cue once).
    a.sim.onCarSupersonic = [&a]() { a.audio.playSupersonic(1.0f); };

    // ---- checkpoints are reached by proximity while driving, and nothing
    // else on screen announces it (Reset Shot is the only visible
    // consequence), so say it out loud the moment it happens.
    a.sim.onCheckpointReached = [&a](int idx, int total) {
        pushToast(a, "Checkpoint " + std::to_string(idx + 1) + " / " + std::to_string(total),
                  2.5);
    };

    // Every aim attempt teleports the car back behind the ball: snap the
    // camera rather than letting it swing across the whole pitch.
    a.sim.onAimAttemptStart = [&a]() { a.camResetPending = true; };
    if (startAim) a.sim.startAimTrainer(a.settings.aim);
    if (startAir) a.sim.startAirDribble(a.settings.freeplay);
    if (startCarControl) a.sim.startCarControlTrainer(a.settings.carControl);

    applyGraphics(a);

    // ---- main loop
    bool running = true;
    uint64_t prevFreq = SDL_GetPerformanceFrequency();
    uint64_t prevCount = SDL_GetPerformanceCounter();
    float fpsSmoothed = 60.0f;

    while (running) {
        uint64_t nowCount = SDL_GetPerformanceCounter();
        float dt = float(nowCount - prevCount) / float(prevFreq);
        prevCount = nowCount;
        if (dt > 0.25f) dt = 0.25f;
        if (dt <= 0) dt = 1.0f / 60.0f;
        if (dt > 0.0001f)
            fpsSmoothed = fpsSmoothed * 0.92f + (1.0f / dt) * 0.08f;
        a.nowSec += dt;

        // Game speed (Settings > Freeplay, 0-150%): one clock for the physics
        // and everything driven by it. 0 freezes the world mid-frame; the
        // wall-clock dt above keeps running so fps, audio and camera swivel
        // behave normally while it's frozen.
        const float gdt =
            dt * clampf(a.settings.freeplay.gameSpeed, 0.0f, 150.0f) * (1.0f / 100.0f);

        // ---------------- events
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            ImGui_ImplSDL2_ProcessEvent(&ev);
            if (ev.type == SDL_QUIT) running = false;
            if (ev.type == SDL_WINDOWEVENT &&
                ev.window.event == SDL_WINDOWEVENT_FOCUS_LOST) {
                SDL_SetRelativeMouseMode(SDL_FALSE);
            }
            a.input.handleEvent(ev);
        }

        a.input.update();

        // ---------------- action edges
        // The selftest runs a scripted timeline: stray input must not derail
        // it. SDL gamepad events go to every app reading the device, so a
        // session running alongside this one (Pause mid-run, a Reset Shot
        // during the drop) would otherwise desync the phases - and without
        // this gate the test is only reproducible when nobody touches a pad.
        bool escSwallowed = a.input.consumeSwallowedEsc();
        // A typed-value popup claims Esc to cancel the edit. It cannot reach
        // the toggle in the frame the key goes down (this runs on raw state,
        // before ImGui::NewFrame()), so it reports itself and the toggle waits
        // a frame. First Esc cancels the edit, a second closes the menu.
        const bool valueEntryTakesEsc =
            a.menuOpen && a.settingsUI.valueEntryOpen();
        if (a.input.pressed(Action::Pause) && !escSwallowed && !selfTest &&
            !valueEntryTakesEsc) {
            a.menuOpen = !a.menuOpen;
            if (a.menuOpen) {
                a.input.cancelCapture();
                SDL_SetRelativeMouseMode(SDL_FALSE);
            }
            if (!a.menuOpen) a.needSave = true;  // save when leaving the menu too
            a.audio.playMenu(0.7f);              // menu open/close blip
        }
        if (a.input.pressed(Action::ToggleStats) && !selfTest)
            a.statsVisible = !a.statsVisible;

        if (!a.menuOpen && !selfTest) {
            // Launch Ball / Take Possession are "Previous / Next Session" while
            // a custom map is loaded, and keep their freeplay meaning on the
            // default arena - so both contexts stay fully playable. Reset
            // Shot returns to the last checkpoint reached on a map (see
            // Sim::resetShot).
            const bool onMap = a.sim.hasMap();
            const bool onAim = a.sim.aimActive();
            const bool onAir = a.sim.airDribbleActive();
            const bool onCC = a.sim.carControlActive();
            if (a.input.pressed(Action::LaunchBall)) {
                if (onAir) {
                    a.sim.restartAirDribble(a.settings.freeplay);
                    a.camResetPending = true;
                } else if (onAim || onCC) {
                    // Launch Ball / Take Possession are checkpoint keys on a
                    // map; the built-in modes own their own placement.
                } else if (onMap) {
                    a.sim.cycleSession(-1);
                    a.camResetPending = true;
                } else {
                    a.sim.launchBall(a.settings.freeplay);
                }
            }
            if (a.input.pressed(Action::Dribble) && !onAim && !onAir && !onCC)
                a.sim.startDribble();
            if (a.input.pressed(Action::TakePossession)) {
                if (onAim || onAir || onCC) {
                    // disabled while a built-in mode is active
                } else if (onMap) {
                    a.sim.cycleSession(1);
                    a.camResetPending = true;
                } else {
                    a.sim.takePossession();
                }
            }
            if (a.input.pressed(Action::ResetShot)) {
                if (onAir) {
                    a.sim.restartAirDribble(a.settings.freeplay);
                } else if (onAim) {
                    a.sim.resetAimAttempt(false);   // retake the same target
                } else if (onCC) {
                    a.sim.restartCarControlTrainer(a.settings.carControl);
                } else {
                    a.sim.resetShot(a.settings.freeplay.resetShotPreset);
                }
                a.camResetPending = true;
            }
            if (a.input.pressed(Action::RefillBoost) && !onAim && !onAir &&
                !onCC) {
                a.sim.refillBoost(a.settings.freeplay.refillAmount);
            }
        }

        // ---------------- custom maps
        // The Map tab only queues requests; they are resolved here, before
        // stepping, so a freshly loaded map gets its checkpoint reset applied
        // in the same frame it lands.
        if (a.mapTab.unloadRequest) {
            a.mapTab.unloadRequest = false;
            a.mapJob.reset();  // nothing applied yet, dropping it is safe
            if (a.sim.hasMap()) {
                a.sim.unloadMap();
                pushToast(a, "Back to the default arena", 2.5);
            }
        }

        // Test hook: queue a second load once the first one has landed, so a
        // map-to-map swap (renderer + collision) can be exercised without
        // driving the file browser.
        static const char* swapMap = std::getenv("CARBALLER_START_MAP2");
        static bool swapQueued = false;
        if (swapMap && !swapQueued && a.sim.hasMap() && !a.mapJob) {
            swapQueued = true;
            a.mapTab.loadRequest = swapMap;
        }

        if (!a.mapTab.loadRequest.empty()) {
            if (a.mapJob) {
                pushToast(a, "Already loading " + a.mapTab.loadingName, 2.5);
                a.mapTab.loadRequest.clear();
            } else {
                a.mapJob = std::make_unique<MapJob>();
                a.mapJob->path = a.mapTab.loadRequest;
                a.mapJob->name = baseName(a.mapTab.loadRequest);
                a.mapTab.loadRequest.clear();
                a.mapTab.loading = true;
                a.mapTab.loadingName = a.mapJob->name;
                MapJob* job = a.mapJob.get();
                // Parsing is pure input -> MapData, so it never touches the
                // live simulation or GL. Only the finished result is handed
                // back on the main thread (Leth takes ~1.8s to parse).
                job->th = std::thread([job] {
                    job->ok = maploader::loadMap(job->path, &job->data, &job->error);
                    job->done = true;
                });
            }
        }

        if (a.mapJob && a.mapJob->done.load()) {
            a.mapJob->th.join();
            const std::string name = a.mapJob->name;
            std::string reason;
            bool applied = false;
            if (a.mapJob->ok) {
                applied = a.sim.applyMap(std::move(a.mapJob->data), &reason);
                if (applied) {
                    a.mapTab.error.clear();
                    a.camResetPending = true;
                    pushToast(a, "Loaded " + name);
                } else if (reason.empty()) {
                    reason = "map has no collidable geometry";
                }
            } else {
                reason = a.mapJob->error.empty() ? "could not read package" : a.mapJob->error;
            }
            a.mapJob.reset();

            a.mapTab.loading = false;
            a.mapTab.loadingName.clear();
            if (!applied) {
                // A failed load always ends on the default arena.
                a.sim.unloadMap();
                a.mapTab.error = "Loading " + name + " failed: " + reason;
                pushToast(a, "Loading " + name + " failed", 4.0, true);
            }
        }

        // checkpoint stepping from the Map tab's Prev / Next buttons
        if (a.mapTab.cycleRequest != 0 && a.sim.hasMap()) {
            a.sim.cycleSession(a.mapTab.cycleRequest);
            a.camResetPending = true;
        }
        a.mapTab.cycleRequest = 0;

        // ---- built-in aim trainer requests (Aim Trainer tab)
        if (a.aimTab.startRequest) {
            a.aimTab.startRequest = false;
            a.sim.startAimTrainer(a.settings.aim);
            a.camResetPending = true;
            pushToast(a, "Aim Trainer: hit the green square", 3.0);
        }
        if (a.aimTab.stopRequest) {
            a.aimTab.stopRequest = false;
            a.sim.stopAimTrainer();
            a.camResetPending = true;
            pushToast(a, "Aim Trainer stopped", 2.5);
        }
        if (a.aimTab.resetRequest) {
            a.aimTab.resetRequest = false;
            if (a.sim.aimActive()) a.sim.resetAimAttempt(false);
            a.camResetPending = true;
        }

        // ---- built-in air dribble challenge requests (Air Dribble tab)
        if (a.airTab.startRequest) {
            a.airTab.startRequest = false;
            a.sim.startAirDribble(a.settings.freeplay);
            a.camResetPending = true;
            pushToast(a, "Air Dribble: touch the ball to start the clock", 3.0);
        }
        if (a.airTab.stopRequest) {
            a.airTab.stopRequest = false;
            a.sim.stopAirDribble();
            a.camResetPending = true;
            pushToast(a, "Air Dribble stopped", 2.5);
        }
        if (a.airTab.restartRequest) {
            a.airTab.restartRequest = false;
            a.sim.restartAirDribble(a.settings.freeplay);
            a.camResetPending = true;
        }

        // ---- built-in car control trainer requests
        if (a.carControlTab.startRequest) {
            a.carControlTab.startRequest = false;
            a.sim.startCarControlTrainer(a.settings.carControl);
            a.camResetPending = true;
            pushToast(a, "Car Control: match the incoming ghost's orientation", 3.0);
        }
        if (a.carControlTab.stopRequest) {
            a.carControlTab.stopRequest = false;
            a.sim.stopCarControlTrainer();
            a.camResetPending = true;
            pushToast(a, "Car Control stopped", 2.5);
        }
        if (a.carControlTab.restartRequest) {
            a.carControlTab.restartRequest = false;
            a.sim.restartCarControlTrainer(a.settings.carControl);
            a.camResetPending = true;
        }
        if (a.sim.carControlActive())
            a.sim.applyCarControlSettings(a.settings.carControl);
        if (a.sim.aimActive())
            a.sim.applyAimSettings(a.settings.aim);

        // what the Aim Trainer tab shows
        {
            const AimTrainerState& as = a.sim.aimState();
            a.aimTab.active = as.active;
            a.aimTab.streak = as.streak;
            a.aimTab.best = as.best;
            a.aimTab.attempts = as.attempts;
            a.aimTab.hits = as.hits;
        }

        // what the Air Dribble tab shows
        {
            const AirDribbleState& as = a.sim.airDribbleState();
            a.airTab.active = as.active;
            a.airTab.phase = as.phase;
            a.airTab.time = as.time;
            a.airTab.best = as.best;
            a.airTab.stopReason = as.stopReason;
        }

        // what the Car Control tab shows
        {
            const CarControlState& cs = a.sim.carControlState();
            a.carControlTab.active = cs.active;
            a.carControlTab.phase = cs.phase;
            a.carControlTab.round = std::min(cs.round, cs.rounds);
            a.carControlTab.rounds = cs.rounds;
            a.carControlTab.passed = cs.passed;
            a.carControlTab.attempts = cs.attempts;
            a.carControlTab.lastScore = cs.lastScore;
            a.carControlTab.lastAngle = cs.lastAngle;
            a.carControlTab.liveScore = cs.liveScore;
            a.carControlTab.liveAngle = cs.liveAngle;
            a.carControlTab.lastResult = cs.lastResult;
            a.carControlTab.average =
                cs.attempts > 0 ? cs.scoreSum / float(cs.attempts) : 0.0f;
            a.carControlTab.bestScore = cs.bestScore;
            a.carControlTab.lastPass = cs.lastPass;
        }

        // what the Map tab shows
        a.mapTab.loaded = a.sim.hasMap();
        a.mapTab.loadedName = a.sim.hasMap() ? a.sim.mapData().fileName : std::string();
        a.mapTab.sessions = a.sim.sessionCount();
        a.mapTab.session = a.sim.sessionIndex();
        a.mapTab.derivedSessions =
            a.sim.hasMap() ? a.sim.mapData().stats.derivedSessions : 0;

        // Keep the renderer's copy of the geometry in step with the sim. Keyed
        // on the map generation, not on hasMap(): loading map B over map A
        // leaves hasMap() true on both sides, so a presence check kept A's
        // geometry on screen (and B's collision under the car) after a swap.
        if (a.sim.mapGen() != a.rendererMapGen) {
            a.rendererMapGen = a.sim.mapGen();
            a.renderer.setMap(a.sim.hasMap() ? &a.sim.mapData() : nullptr);
        }

        // ball cam mode
        if (a.settings.cam.ballCamToggle) {
            if (a.input.pressed(Action::BallCam))
                a.cam.setMode(a.cam.desiredMode() == CamMode::Ball ? CamMode::Car
                                                                   : CamMode::Ball);
        } else {
            a.cam.setMode(a.input.held(Action::BallCam) ? CamMode::Ball : CamMode::Car);
        }

        // mouse swivel: relative mode while playing
        bool wantRelative = !a.menuOpen && a.settings.cam.mouseSwivel;
        static int lastRelative = -1;
        int rel = wantRelative ? 1 : 0;
        if (rel != lastRelative) {
            SDL_SetRelativeMouseMode(rel ? SDL_TRUE : SDL_FALSE);
            lastRelative = rel;
        }

        // ---------------- controls + sim
        float steerVisual = 0;
        if (a.menuOpen) {
            a.sim.car()->controls = RocketSim::CarControls();
            a.sim.setCarControlDarInput(0);
        } else {
            a.input.buildControls(a.sim.car()->controls);
            // What the player is actually holding on the DAR keys (not free
            // air roll): reactive car-control guidance follows this.
            const float arL = a.input.value(Action::AirRollLeft);
            const float arR = a.input.value(Action::AirRollRight);
            a.sim.setCarControlDarInput(
                arR > arL + 0.01f ? 1 : (arL > arR + 0.01f ? -1 : 0));
            // mirror buildControls' steer for front-wheel visuals
            steerVisual = a.input.steerCommand();
        }

        // ---------------- scripted self-test (CARBALLER_SELFTEST=1)
        // Phase A: full throttle + steer right (verify nose drifts right on screen).
        // Phase B: brake to stop, then jump -> front flip -> hold opposite pitch
        //          (flip cancel must arrest rotation and never auto-roll/half-flip).
        static float stT = 0.0f;
        if (selfTest && !a.menuOpen) {
            stT += dt;
            a.cam.setMode(CamMode::Ball);  // fixed-view ground truth for nose drift
            auto& c = a.sim.car()->controls;
            c = RocketSim::CarControls();
            if (stT < 1.6f) {
                c.throttle = 1.0f;
                c.steer = 1.0f;  // steer right
            } else if (stT < 3.0f) {
                c.throttle = -1.0f;  // brake to a stop
            } else if (stT < 7.5f) {
                float u = stT - 3.0f;
                if (u < 0.05f) c.jump = true;                       // jump 1
                else if (u < 0.10f) {}                              // release
                else if (u < 0.16f) { c.jump = true; c.pitch = -1; } // dodge: front flip
                else if (u < 0.55f) c.pitch = -1;                   // let flip develop
                else c.pitch = 1;                                   // opposite pitch: cancel
            } else if (stT < 16.0f) {
                // visual phase: reset to kickoff, drive + boost toward the ball
                // (screenshots validate ball-cam centering + boost particles)
                static bool stReset = false;
                if (!stReset) {
                    a.sim.resetShot(0);
                    a.camResetPending = true;
                    stReset = true;
                }
                c.throttle = 1.0f;
                c.boost = true;
            } else if (stT < 20.5f) {
                // flip reset phase: hang the car level, right over the center
                // ball, a short drop up with its jump already spent - the
                // four-wheel landing has to trip the flip reset indicator
                // (see the "flip reset obtained" / fr= telemetry).
                static bool frDrop = false;
                static bool frLift = false;
                if (!frDrop) {
                    a.sim.resetShot(4);   // clean slate: ball to center, car fresh
                    a.camResetPending = true;
                    RocketSim::CarState cs = a.sim.car()->GetState();
                    cs.pos = RocketSim::Vec(0, 0, 245.0f);   // ~60 uu above the ball
                    cs.vel = RocketSim::Vec(0, 0, 0);
                    cs.angVel = RocketSim::Vec(0, 0, 0);
                    cs.isOnGround = false;
                    cs.hasJumped = true;    // jump already used: landing grants it back
                    cs.hasDoubleJumped = false;
                    cs.hasFlipped = false;
                    cs.isFlipping = false;
                    cs.isJumping = false;
                    cs.airTime = 0;
                    cs.airTimeSinceJump = 0;
                    a.sim.car()->SetState(cs);
                    frDrop = true;
                }
                // Once the reset is banked, lift the car into open air and give
                // it a roll: the disc has to stay lit while airborne (it only
                // clears on a floor landing or when the flip is used) and it
                // has to tumble *with* the car, since it rides the car's own
                // underside rather than hanging level with the world.
                if (!frLift && stT >= 17.4f) {
                    RocketSim::CarState cs = a.sim.car()->GetState();
                    cs.pos = RocketSim::Vec(0, 500, 800);   // in frame + ~1.6s of fall
                    cs.vel = RocketSim::Vec(0, 0, 0);
                    cs.angVel = RocketSim::Vec(0, 1.2f, 0); // roll about world Y
                    a.sim.car()->SetState(cs);
                    a.camResetPending = true;
                    frLift = true;
                }
            } else {
                std::fprintf(stderr, "[st] selftest complete\n");
                running = false;
            }
            steerVisual = c.steer;
        }

        a.sim.paused = a.menuOpen;
        a.sim.advance(gdt);

        SimSnapshot snap = a.sim.snapshot(a.sim.paused ? 1.0f
                                                       : clampf(float(a.sim.accumAlpha()), 0, 1));

        // ---------------- sound loops: boost while flames fly; the engine
        // hum runs whenever play is active (idle = low pitch, no input
        // needed), pitched by speed up to supersonic.
        {
            const float spd = clampf(snap.carVel.len() / 2300.0f, 0.0f, 1.0f);
            a.audio.setMotorLoop(!a.menuOpen, spd);
            a.audio.setBoostLoop(!a.menuOpen && snap.boosting);
        }

        // RL-style gamepad feedback: rumble on boost activation + hard landings
        // (ball impacts rumble in onBallHit above).
        if (a.settings.ctrl.vibration && !a.menuOpen) {
            static bool prevBoost = false, prevGround = true;
            static float prevVelZ = 0.0f;
            if (snap.boosting && !prevBoost) a.input.rumble(0.25f, 0.10f, 120);
            if (snap.onGround && !prevGround && prevVelZ < -700.0f)
                a.input.rumble(clampf(-prevVelZ / 2500.0f, 0.2f, 0.7f), 0.2f, 120);
            prevBoost = snap.boosting;
            prevGround = snap.onGround;
            prevVelZ = snap.carVel.z;
        }

        if (a.camResetPending) {
            a.cam.reset(snap, a.settings.cam);
            a.camResetPending = false;
        }

        // camera
        float swX = 0, swY = 0;
        bool mouseSwivel = false, otherSwivel = false;
        a.input.swivel(swX, swY, mouseSwivel, otherSwivel);
        a.cam.update(dt, a.settings.cam, snap, swX, swY, mouseSwivel, otherSwivel);

        // Car-control trainer: a fixed chase view downfield. The player's car
        // itself rotates freely, so a car-cam would spin the whole world while
        // they try to match the ghost.
        if (a.sim.carControlActive()) {
            const CarControlState& cs = a.sim.carControlState();
            a.cam.eye = cs.anchor + V3(0, -500, 160);
            a.cam.target = cs.anchor + V3(0, 2600, -40);
            a.cam.up = V3(0, 0, 1);
            a.cam.setViewFov(a.settings.cam.fov);
        }

        // particles
        a.particles.update(gdt);
        if (!a.menuOpen && a.settings.gfx.flipStreaks && snap.flipping) {
            const int q = a.settings.gfx.particleQuality;
            const float rate = q == 0 ? 42.0f : q == 1 ? 65.0f : 90.0f;
            a.streakAccum += rate * gdt;
            while (a.streakAccum >= 1.0f) {
                a.streakAccum -= 1.0f;
                a.particles.spawnFlipStreaks(snap.carPos, snap.carF,
                                              snap.carR, snap.carU,
                                              snap.carVel, snap.carAngVel);
            }
        } else {
            a.streakAccum = 0;
        }
        if (!a.menuOpen && snap.boosting) {
            float rate = a.settings.gfx.particleQuality == 0 ? 220.0f
                        : a.settings.gfx.particleQuality == 1 ? 380.0f
                                                              : 560.0f;
            a.boostAccum += rate * gdt;
            V3 exhaust = snap.carPos + snap.carF * -44.0f + snap.carU * 16.0f;
            V3 dirBack = snap.carF * -1.0f;
            while (a.boostAccum >= 1.0f) {
                a.boostAccum -= 1.0f;
                a.particles.spawnBoost(exhaust, dirBack, 1);
            }
        }

        // ---------------- render
        int dw = 0, dh = 0;
        SDL_GL_GetDrawableSize(a.window, &dw, &dh);

        RenderParams rp;
        rp.width = dw;
        rp.height = dh;
        rp.dt = gdt;
        rp.snap = &snap;
        rp.steerInput = steerVisual;
        rp.fovX = a.cam.viewFov() * (float)M_PI / 180.0f;
        rp.showBallRing = a.settings.cam.ballFloorProjection;
        rp.showShadows = true;
        rp.showHitboxes = a.settings.gfx.showHitboxes;
        rp.showFlipReset = a.settings.cam.flipResetIndicator;
        rp.wallOpacity = a.settings.gfx.wallOpacity;
        rp.flatArena = a.sim.airDribbleActive();
        rp.improvedLighting = a.settings.gfx.improvedLighting;
        rp.grassTexture = a.settings.gfx.grassTexture;
        rp.useSkyboxHdri = a.settings.gfx.useSkyboxHdri;
        rp.skyboxHdriPath = a.settings.gfx.skyboxHdriPath;
        rp.carFinish.color = V3(a.settings.freeplay.carFinishColor[0],
                                a.settings.freeplay.carFinishColor[1],
                                a.settings.freeplay.carFinishColor[2]);
        rp.carFinish.metallic = a.settings.freeplay.carFinishMetallic;
        rp.carFinish.roughness = a.settings.freeplay.carFinishRoughness;
        rp.carInner.color = V3(a.settings.freeplay.carInnerColor[0],
                               a.settings.freeplay.carInnerColor[1],
                               a.settings.freeplay.carInnerColor[2]);
        rp.carInner.metallic = a.settings.freeplay.carInnerMetallic;
        rp.carInner.roughness = a.settings.freeplay.carInnerRoughness;
        rp.aim = &a.sim.aimState();
        rp.carControl = a.sim.carControlActive() ? &a.sim.carControlState() : nullptr;
        a.renderer.render(a.cam, rp, a.particles);

        // ---------------- self-test telemetry
        if (selfTest) {
            // One-shot marker: proves the flip reset phase actually tripped
            // the indicator (scanned in CI logs).
            static bool frLogged = false;
            if (!frLogged && snap.flipReset) {
                frLogged = true;
                std::fprintf(stderr, "[st] flip reset obtained (indicator on) t=%.2f\n", stT);
            }
            static float nextLog = 0.1f;
            if (stT >= nextLog) {
                const auto& c = a.sim.car()->controls;
                float cx = 0, cy = 0, nx = 0, ny = 0;
                bool ok = a.renderer.project(snap.carPos, cx, cy) &&
                          a.renderer.project(snap.carPos + snap.carF * 300.0f, nx, ny);
                float yaw = std::atan2(snap.carF.y, snap.carF.x);
                V3 db = snap.ballPos - snap.carPos;
                float dist = std::sqrt(db.x * db.x + db.y * db.y + db.z * db.z);
                float bx = 0, by = 0;
                bool okB = a.renderer.project(snap.ballPos, bx, by);
                std::fprintf(stderr,
                             "[st] t=%5.2f yaw=%6.2f Fz=%+.2f Uz=%+.2f Rz=%+.3f "
                             "pR=%+6.2f fR=%+5.2f yR=%+6.2f d=%4.0f ndx=%s%+5.0f "
                             "ball=%s%3.0f,%3.0f fps=%3.0f fr=%d carXY=%s%3.0f,%3.0f "
                             "ctl(t%+.0f s%+.0f p%+.0f j%.0f)\n",
                             stT, yaw, snap.carF.z, snap.carU.z, snap.carR.z,
                             snap.carAngVel.dot(snap.carR),
                             snap.carAngVel.dot(snap.carF),
                             snap.carAngVel.dot(snap.carU),
                             dist, ok ? "" : "na ", ok ? nx - cx : 0.0f,
                             okB ? "" : "na ", okB ? bx : 0.0f, okB ? by : 0.0f,
                             fpsSmoothed, snap.flipReset ? 1 : 0,
                             ok ? "" : "na ", ok ? cx : 0.0f, ok ? cy : 0.0f,
                             c.throttle, c.steer, c.pitch, c.jump ? 1.0f : 0.0f);
                nextLog += 0.1f;
            }
        }

        // ---------------- UI
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplSDL2_NewFrame();
        ImGui::NewFrame();

        a.hud.draw(snap, a.cam, a.renderer, a.settings, a.sim, dw, dh, fpsSmoothed,
                   a.statsVisible, a.menuOpen);

        // BakkesMod-style stick overlay (bottom left): sample the left stick at
        // a fixed 120 Hz, run it through the deadzone/shape math, and keep the
        // most recent OUTPUT values as a trail. Drawn even while the menu is
        // open, so deadzone sliders can be tuned live.
        if (a.settings.misc.stickOverlay) {
            constexpr float kSampleHz = 120.0f;
            const int maxPts = std::max(20, std::min(400, a.settings.misc.stickTrail));
            float rx = 0, ry = 0;
            a.input.rawLeftStick(rx, ry);
            rx = clampf(rx, -1.0f, 1.0f);
            ry = clampf(ry, -1.0f, 1.0f);
            float ox = 0, oy = 0;
            applyDeadzoneShape(a.settings.ctrl.deadzone, a.settings.ctrl.deadzoneShape,
                               rx, ry, ox, oy);
            ox = clampf(ox, -1.0f, 1.0f);
            oy = clampf(oy, -1.0f, 1.0f);
            // plot the OUTPUT (post-deadzone), so the shape's effect is visible
            const StickPoint sp{ox, oy,
                                std::fabs(ox) < 1e-4f && std::fabs(oy) < 1e-4f};
            a.stickSampleAccum += gdt;
            for (int budget = 8; a.stickSampleAccum >= 1.0f / kSampleHz && budget > 0;
                 budget--) {
                a.stickSampleAccum -= 1.0f / kSampleHz;
                a.stickTrail.push_back(sp);
            }
            if ((int)a.stickTrail.size() > maxPts)
                a.stickTrail.erase(a.stickTrail.begin(),
                                   a.stickTrail.end() - maxPts);
            drawStickOverlay(a.settings.misc, a.stickTrail, dw, dh);
        } else {
            a.stickTrail.clear();
            a.stickSampleAccum = 0;
        }

        // ---------------- toasts (top-right, over everything)
        for (size_t i = 0; i < a.toasts.size();) {
            if (a.toasts[i].until <= a.nowSec)
                a.toasts.erase(a.toasts.begin() + (long)i);
            else
                i++;
        }
        if (!a.toasts.empty()) {
            ImGui::SetNextWindowPos(ImVec2(float(dw) - 12.0f, 12.0f), ImGuiCond_Always,
                                    ImVec2(1.0f, 0.0f));
            ImGui::SetNextWindowBgAlpha(0.88f);
            const ImGuiWindowFlags flags =
                ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoInputs |
                ImGuiWindowFlags_NoFocusOnAppearing;
            if (ImGui::Begin("##toasts", nullptr, flags)) {
                for (const Toast& t : a.toasts) {
                    ImGui::PushStyleColor(ImGuiCol_Text, t.error ? ImVec4(1.0f, 0.42f, 0.40f, 1.0f)
                                                                 : ImVec4(0.93f, 0.95f, 0.98f, 1.0f));
                    ImGui::TextUnformatted(t.text.c_str());
                    ImGui::PopStyleColor();
                }
            }
            ImGui::End();
        }

        if (a.menuOpen) {
            // pause hint
            ImGui::SetNextWindowPos(ImVec2(dw * 0.5f, 24), ImGuiCond_Always, ImVec2(0.5f, 0));
            ImGui::SetNextWindowBgAlpha(0.55f);
            if (ImGui::Begin("##pause", nullptr,
                             ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                 ImGuiWindowFlags_AlwaysAutoResize)) {
                ImGui::TextUnformatted("PAUSED  -  Esc to resume");
            }
            ImGui::End();

            bool pOpen = true;
            if (a.settingsUI.draw(a.settings, a.input, &pOpen, a.mapTab, a.aimTab,
                                  a.airTab, a.carControlTab)) {
                a.needSave = true;
                a.sim.applyControlSettings(a.settings.ctrl);
                a.sim.applyFreeplaySettings(a.settings.freeplay);
                applyGraphics(a);
                a.audio.setMasterVolume(a.settings.sound.volume);
                a.audio.setVolumes(a.settings.sound);

                // Car Body switch: respawn the sim on the new hitbox and
                // rebuild the car/ball meshes to match.
                bool rebuildAssets = false;
                if (a.activeCarBody != a.settings.freeplay.carBody) {
                    a.activeCarBody = a.settings.freeplay.carBody;
                    a.sim.shutdown();
                    if (a.sim.init(meshDir, a.activeCarBody)) {
                        a.sim.applyControlSettings(a.settings.ctrl);
                        a.sim.applyFreeplaySettings(a.settings.freeplay);
                        rebuildAssets = true;
                        const RocketSim::CarConfig& cfg = a.sim.car()->config;
                        a.renderer.setHitboxDims(
                            V3(cfg.hitboxSize.x, cfg.hitboxSize.y, cfg.hitboxSize.z),
                            V3(cfg.hitboxPosOffset.x, cfg.hitboxPosOffset.y,
                               cfg.hitboxPosOffset.z),
                            a.sim.arena()->ball->GetRadius());
                        a.camResetPending = true;
                        pushToast(a, a.activeCarBody == 1
                                         ? "Dominus - Dominus hitbox"
                                         : "Fennec - Octane hitbox", 3.0);
                    } else {
                        std::fprintf(stderr, "[app] sim re-init failed\n");
                    }
                }
                if (a.activeDetailedFennec != a.settings.freeplay.detailedFennec) {
                    a.activeDetailedFennec = a.settings.freeplay.detailedFennec;
                    rebuildAssets = true;
                }
                if (a.activeDetailedBall != a.settings.freeplay.detailedBall) {
                    a.activeDetailedBall = a.settings.freeplay.detailedBall;
                    rebuildAssets = true;
                }
                if (rebuildAssets)
                    a.renderer.rebuildAssets(meshDir, findModelDir(),
                                             a.activeCarBody,
                                             a.activeDetailedFennec,
                                             a.activeDetailedBall);
            }
            if (!pOpen) {
                a.menuOpen = false;
                a.needSave = true;
            }
        }

        if (a.needSave) {
            a.settings.binds = a.input.bindings();
            a.settings.save("settings.json");
            a.needSave = false;
        }

        // menu sfx: any widget the click activated (buttons, sliders, tabs)
        if (io.MouseClicked[0] && ImGui::GetActiveID() != 0) a.audio.playMenu();

        ImGui::Render();
        glViewport(0, 0, dw, dh);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        SDL_GL_SwapWindow(a.window);

        // ---------------- frame cap (when vsync is off)
        if (!a.settings.gfx.vsync && a.settings.gfx.fpsCap > 0) {
            uint64_t end = SDL_GetPerformanceCounter();
            double target = 1.0 / double(a.settings.gfx.fpsCap);
            double elapsed = double(end - nowCount) / double(prevFreq);
            if (elapsed < target) {
                double remain = (target - elapsed) * 1000.0;
                if (remain > 0.5)
                    SDL_Delay(uint32_t(remain));
                else
                    std::this_thread::yield();
            }
        }
    }

    // ---------------- shutdown
    a.settings.binds = a.input.bindings();
    a.settings.save("settings.json");

    a.audio.shutdown();
    a.renderer.shutdown();
    a.sim.shutdown();
    a.input.shutdown();

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplSDL2_Shutdown();
    ImGui::DestroyContext();

    SDL_GL_DeleteContext(a.glctx);
    SDL_DestroyWindow(a.window);
    SDL_Quit();
    return 0;
}
