#pragma once
#include "../input/input.h"
#include "../settings/settings.h"

#include <string>
#include <utility>
#include <vector>

// State shared between the Map tab and the app loop. The tab never touches
// the simulation or the renderer itself - it only sets one-shot requests
// (loadRequest / unloadRequest) which the app consumes each frame, and reads
// back what is currently loaded for display.
struct MapTabState {
    std::string loadRequest;     // non-empty: app should start loading this path
    bool unloadRequest = false;  // app should return to the default arena
    int cycleRequest = 0;        // -1 / +1: step through checkpoints
    bool loading = false;        // a parse job is in flight (tab shows "Loading..")
    std::string loadingName;     // file name of the in-flight load

    bool loaded = false;
    std::string loadedName;      // file name only, for the status line
    int sessions = 0;
    int session = 0;
    int derivedSessions = 0;     // checkpoints built from the map's PathNodes
    std::string error;           // most recent load failure
};

// State shared between the Aim Trainer tab and the app loop. Like the Map tab,
// the UI only sets one-shot requests; app.cpp starts/stops the mode in the sim.
struct AimTabState {
    bool startRequest = false;
    bool stopRequest = false;
    bool resetRequest = false;   // re-arm the current shot (same target)

    bool active = false;
    int streak = 0;
    int best = 0;
    int attempts = 0;
    int hits = 0;
};

// State shared between the Air Dribble tab and the app loop. The UI only sets
// one-shot requests; app.cpp owns the sim calls and mirrors the live state back.
struct AirTabState {
    bool startRequest = false;
    bool stopRequest = false;
    bool restartRequest = false;

    bool active = false;
    int phase = 0;        // 0 waiting, 1 running, 2 finished
    float time = 0;
    float best = 0;
    int stopReason = 0;   // 1 ground, 2 grounded car touch
};

// State shared between the Car Control tab and the app loop.
struct CarControlTabState {
    bool startRequest = false;
    bool stopRequest = false;
    bool restartRequest = false;

    bool active = false;
    int phase = 0;        // 0 ghost inbound, 1 result pause, 2 complete
    int round = 1;
    int rounds = 1;
    int passed = 0;
    int attempts = 0;
    float lastScore = 0;
    float lastAngle = 0;
    float liveScore = 0;
    float liveAngle = 0;
    float average = 0;
    float bestScore = 0;
    int lastResult = 0;
    bool lastPass = false;
};

class SettingsUI {
public:
    // Draws the settings window. Returns true if any setting value changed
    // (caller should re-apply things like vsync, and save).
    bool draw(Settings& settings, InputSystem& input, bool* pOpen, MapTabState& map,
              AimTabState& aim, AirTabState& air, CarControlTabState& carControl);

    // True while a right-click "type a value" popup is showing, as of the
    // most recent draw(). app.cpp holds the menu's Escape while this is set,
    // so Escape cancels the edit first and only a second press resumes.
    // Reset on both draw() exits, so a closed menu never reports true.
    bool valueEntryOpen() const { return valueEntryOpen_; }

    bool anyChanged = false;   // set by draw() when a value changed this frame

    // Test hook: force the Map tab to come to the front on the next draw
    // (consumed immediately, so it can't fight the user afterwards).
    bool selectMapTab = false;

private:
    // Map tab: in-app browser over .udk/.upk files plus a manual path box.
    void drawMapTab(MapTabState& map, bool& changed);
    void refreshBrowse();
    void drawArenaGraphicsSection(GraphicsSettings& graphics, bool& changed);
    void refreshSkyboxBrowse();

    std::string browseDir_;                       // directory being listed
    std::vector<std::pair<std::string, bool>> browseRows_;  // (name, isDir)
    char pathBuf_[640] = {};
    bool browseError_ = false;
    std::string skyboxBrowseDir_;
    std::vector<std::pair<std::string, bool>> skyboxBrowseRows_;
    bool skyboxBrowseError_ = false;
    bool skyboxPickerOpen_ = false;
    bool valueEntryOpen_ = false;
};
