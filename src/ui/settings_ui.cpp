// Rocket League-style in-game settings menu (ImGui).
// Tabs: Camera / Controls / Freeplay / Graphics / Sound / Bindings / Reset.

#include "settings_ui.h"

#include <imgui.h>

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <initializer_list>
#include <string>

namespace {

// ------------------------------------------------------------------------
// RL-style widget helpers. Each one flips *changed (bool&) when the user
// edits a value, so draw() can report "something changed this frame".
// ------------------------------------------------------------------------

// Right-clicking a slider opens this popup to type the exact value in
// instead of dragging to it. Enter applies it and closes; Esc closes it and
// throws the edit away, which means it has to beat ImGui at its own game (see
// below). Text that isn't a number is ignored - the setting keeps the value
// it had - and a number past either end snaps to the end the slider would
// have clamped to anyway, so the typed path and the dragging path always
// agree on the range.
// (Ctrl+click/double-click already reach ImGui's own temp input; this is
// the mouse-only way round.)
//
// Esc is caught here, before the field sees it. ImGui's own Esc routing
// (imgui_widgets.cpp, InputText) never closes a popup that owns a text
// field: it rewrites the buffer back to what was there when focus was taken,
// which trips IsItemDeactivatedAfterEdit() and hands that reverted text to
// the setting - the opposite of cancelling. EscapeClearsAll suppresses the
// revert, so the field stays inert and the cancel below is the only thing
// that acts on the key.
//
// Clicking away is deliberately not a third way out. It is genuinely
// inconsistent: a click inside the settings window lands on the window that
// owns the popup, so ImGui leaves the popup up, while a click outside
// dismisses it - and the deactivation either way used to apply the value.
// Promising three ways to close something that closes reliably in one has
// cost more than it saves, so the hint below names Enter and Esc only.
template <typename T, typename Parse>
bool typedValuePopup(const char* id, T* v, T lo, T hi, Parse parse,
                     bool& entryOpen) {
    static char buf[32];
    if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) {
        std::snprintf(buf, sizeof buf, "%.6g", double(*v));  // seed, plain digits
        ImGui::OpenPopup(id);
    }
    if (!ImGui::BeginPopup(id)) return false;

    // Esc before the field: also the frame the popup is raised, so a right
    // click followed by an Esc closes it rather than leaving it stranded.
    const bool cancel = ImGui::IsKeyPressed(ImGuiKey_Escape);
    // Only once BeginPopup() said yes, so other popups drawn the same frame
    // cannot raise the flag. Cleared on close (below) rather than at the top
    // of draw(): the menu's Escape toggle reads it *before* draw() runs, so
    // resetting there would give the popup a dead Escape on its first frame.
    entryOpen = true;

    bool applied = false;
    bool close = cancel;
    if (!cancel) {
        ImGui::SetKeyboardFocusHere();
        ImGui::SetNextItemWidth(120.0f);
        const bool enter =
            ImGui::InputText("##value", buf, sizeof buf,
                             ImGuiInputTextFlags_EnterReturnsTrue |
                                 ImGuiInputTextFlags_CharsDecimal |
                                 ImGuiInputTextFlags_AutoSelectAll |
                                 ImGuiInputTextFlags_EscapeClearsAll);
        if (enter) {
            char* end = nullptr;
            const double x = parse(buf, &end);
            if (end != buf && std::isfinite(x)) {  // "-"/""/garbage: leave it alone
                const T clamped = (x < double(lo)) ? lo
                                                   : (x > double(hi)) ? hi : T(x);
                if (clamped != *v) {
                    *v = clamped;
                    applied = true;
                }
            }
            close = true;
        }
    }
    if (close) {
        entryOpen = false;  // this frame's answer, read by app.cpp
        ImGui::CloseCurrentPopup();
    }
    ImGui::TextDisabled("Enter = apply, Esc = cancel");
    ImGui::EndPopup();
    return applied;
}

inline bool typedValuePopup(const char* id, float* v, float lo, float hi,
                            bool& entryOpen) {
    return typedValuePopup(
        id, v, lo, hi,
        [](const char* s, char** e) { return std::strtod(s, e); }, entryOpen);
}
inline bool typedValuePopup(const char* id, int* v, int lo, int hi,
                            bool& entryOpen) {
    return typedValuePopup(
        id, v, lo, hi,
        [](const char* s, char** e) { return double(std::strtol(s, e, 10)); },
        entryOpen);
}

// Label on the left, slider spanning the rest of the row.
void sliderF(const char* label, float* v, float lo, float hi, const char* fmt,
             bool& changed, bool& entryOpen, const char* tip = nullptr) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    ImGui::SameLine();
    ImGui::PushItemWidth(-FLT_MIN);
    const std::string id = std::string("##") + label;
    if (ImGui::SliderFloat(id.c_str(), v, lo, hi, fmt, ImGuiSliderFlags_AlwaysClamp))
        changed = true;
    // Tip first: the popup below replaces the tooltip's "last item".
    if (tip)
        ImGui::SetItemTooltip("%s\n\nRight-click the slider to type the value in.",
                              tip);
    if (typedValuePopup(id.c_str(), v, lo, hi, entryOpen)) changed = true;
    ImGui::PopItemWidth();
}

void check(const char* label, bool* v, bool& changed, const char* tip = nullptr) {
    if (ImGui::Checkbox(label, v)) changed = true;
    if (tip) ImGui::SetItemTooltip("%s", tip);
}

// Label on the left, combo spanning the rest of the row; picks an index.
void comboIndex(const char* label, int* v, int count, const char* const* items,
                bool& changed, const char* tip = nullptr) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    ImGui::SameLine();
    const std::string id = std::string("##") + label;
    const int cur = (*v >= 0 && *v < count) ? *v : 0;
    ImGui::PushItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo(id.c_str(), items[cur])) {
        for (int i = 0; i < count; i++) {
            if (ImGui::Selectable(items[i], i == *v)) {
                *v = i;
                changed = true;
            }
        }
        ImGui::EndCombo();
    }
    ImGui::PopItemWidth();
    if (tip) ImGui::SetItemTooltip("%s", tip);
}

// Highlighted "waiting for input" button shown in place of a binding while
// InputSystem is capturing; the InputSystem consumes the event itself.
void capturePlaceholder() {
    ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(0.13f, 0.42f, 0.72f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.17f, 0.50f, 0.84f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,  ImVec4(0.10f, 0.34f, 0.60f, 1.0f));
    ImGui::Button("... press a key / mouse / pad button or stick direction (Esc cancels)");
    ImGui::PopStyleColor(3);
}

// ------------------------------------------------------------------------
// Tabs
// ------------------------------------------------------------------------

// Small visual of what a deadzone shape does: the device square, the dead /
// axis-snap region, and a 5x5 grid of sample inputs, each joined by a line to
// where it maps after the deadzone + rescale. Clicking selects the shape. Uses
// the real applyDeadzoneShape() math, so the picture and the stick's actual
// response can never drift apart.
void deadzoneDiagram(const char* id, const char* label, int shape, float dz,
                     int* cur, bool& changed, const char* tip) {
    const float S = 104.0f;
    ImGui::BeginGroup();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton(id, ImVec2(S, S));
    const bool hovered = ImGui::IsItemHovered();
    if (ImGui::IsItemClicked()) {
        *cur = shape;
        changed = true;
    }
    if (tip) ImGui::SetItemTooltip("%s", tip);

    const bool selected = (*cur == shape);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 c(p.x + S * 0.5f, p.y + S * 0.5f);
    const float half = S * 0.5f - 5.0f;

    dl->AddRectFilled(p, ImVec2(p.x + S, p.y + S), IM_COL32(20, 22, 30, 225), 5);
    if (selected)
        dl->AddRect(p, ImVec2(p.x + S, p.y + S), IM_COL32(90, 160, 245, 255), 5, 0, 2.0f);
    else if (hovered)
        dl->AddRect(p, ImVec2(p.x + S, p.y + S), IM_COL32(130, 140, 160, 255), 5);
    else
        dl->AddRect(p, ImVec2(p.x + S, p.y + S), IM_COL32(70, 74, 86, 255), 5);

    // full-range square + crosshair
    dl->AddRect(ImVec2(c.x - half, c.y - half), ImVec2(c.x + half, c.y + half),
                IM_COL32(80, 86, 100, 160));
    const ImU32 grid = IM_COL32(96, 102, 118, 110);
    dl->AddLine(ImVec2(c.x - half, c.y), ImVec2(c.x + half, c.y), grid);
    dl->AddLine(ImVec2(c.x, c.y - half), ImVec2(c.x, c.y + half), grid);

    // dead region / axis-snap region
    const float r = clampf(dz, 0.0f, 1.0f) * half;
    const ImU32 deadFill = IM_COL32(255, 255, 255, 30);
    const ImU32 deadLine = IM_COL32(215, 220, 235, 170);
    // The cross arms: a component inside the deadzone snaps to the axis, so
    // that band is part of the neutral/snap region.
    auto drawCrossArms = [&]() {
        dl->AddRectFilled(ImVec2(c.x - r, c.y - half), ImVec2(c.x + r, c.y + half), deadFill);
        dl->AddRectFilled(ImVec2(c.x - half, c.y - r), ImVec2(c.x + half, c.y + r), deadFill);
    };
    if (shape == DeadzoneCircle) {
        dl->AddCircleFilled(c, r, deadFill, 48);
        dl->AddCircle(c, r, deadLine, 48);
    } else if (shape == DeadzoneCross) {
        // Circle one with the same inner cross: circular boundary + axis arms.
        drawCrossArms();
        dl->AddCircleFilled(c, r, deadFill, 48);
        dl->AddCircle(c, r, deadLine, 48);
    } else {
        // Square (per-axis): the dead/snap region is the cross itself.
        drawCrossArms();
    }

    // sample inputs -> mapped outputs
    const ImU32 inCol = IM_COL32(150, 155, 170, 170);
    const ImU32 outCol = IM_COL32(100, 190, 255, 235);
    for (int iy = 0; iy < 5; iy++) {
        for (int ix = 0; ix < 5; ix++) {
            const float sx = float(ix) * 0.5f - 1.0f;
            const float sy = float(iy) * 0.5f - 1.0f;   // positive = up
            float ox = 0, oy = 0;
            applyDeadzoneShape(dz, shape, sx, sy, ox, oy);
            const ImVec2 pin(c.x + sx * half, c.y - sy * half);
            const ImVec2 pout(c.x + ox * half, c.y - oy * half);
            if (std::fabs(sx) > 0.01f || std::fabs(sy) > 0.01f)
                dl->AddLine(pin, pout, inCol, 1.0f);
            dl->AddCircleFilled(pin, 1.4f, inCol, 6);
            dl->AddCircleFilled(pout, 2.2f, outCol, 8);
        }
    }

    // centered caption
    const float tw = ImGui::CalcTextSize(label).x;
    ImGui::SetCursorScreenPos(ImVec2(p.x + (S - tw) * 0.5f, p.y + S + 3.0f));
    if (selected) ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.45f, 0.72f, 1.0f, 1.0f));
    ImGui::TextUnformatted(label);
    if (selected) ImGui::PopStyleColor();
    ImGui::EndGroup();
}

void drawCameraTab(CameraSettings& c, bool& changed, bool& entryOpen) {
    // RL order (Liquipedia/Epic): shake first, then FOV, Height, Angle,
    // Distance, Stiffness, Swivel Speed, Transition Speed.
    check("Camera Shake", &c.shake, changed,
          "Shake the camera on impacts. Rocket League ships with this ON.");
    check("Invert Swivel", &c.invertSwivel, changed,
          "Invert the vertical camera swivel direction.");
    check("Snap Camera to Default", &c.snap, changed,
          "After you stop swiveling, the camera eases back to its default "
          "angle (Rocket League's snap behavior). Off keeps the swivel where "
          "you left it.");

    sliderF("FOV", &c.fov, 60.0f, 110.0f, "%.0f", changed, entryOpen,
            "Horizontal field of view. Rocket League: 60 - 110 (default 110).");
    sliderF("Height", &c.height, 40.0f, 200.0f, "%.0f", changed, entryOpen,
            "How high above the car the camera floats. Rocket League: 40 - 200 (default 100).");
    sliderF("Angle", &c.angle, -45.0f, 0.0f, "%.0f", changed, entryOpen,
            "Camera pitch relative to the car; negative looks down. Rocket League: -45 - 0 (reference default -5).");
    sliderF("Distance", &c.distance, 100.0f, 400.0f, "%.0f", changed, entryOpen,
            "How far the camera sits behind the car. Rocket League: 100 - 400 (default 270).");
    sliderF("Stiffness", &c.stiffness, 0.0f, 1.0f, "%.2f", changed, entryOpen,
            "How rigidly the camera follows the car. Higher = tighter, lower = floatier. Rocket League: 0 - 1 (reference default 0.40).");
    sliderF("Swivel Speed", &c.swivelSpeed, 1.0f, 10.0f, "%.1f", changed, entryOpen,
            "How fast the camera swivels when you look around. Rocket League: 1 - 10.");
    sliderF("Transition Speed", &c.transitionSpeed, 1.0f, 2.0f, "%.2f", changed, entryOpen,
            "How quickly the camera blends between car cam and ball cam. Rocket League: 1 - 2.");

    ImGui::SeparatorText("Options");

    // RL's wording is "Hold Ball Camera" (checked = hold); we store toggle-first.
    bool hold = !c.ballCamToggle;
    check("Hold Ball Camera", &hold, changed,
          "Rocket League's wording. On: hold the button to keep ball cam on. "
          "Off (default): press once to toggle ball cam.");
    c.ballCamToggle = !hold;
    check("Ball Cam Indicator", &c.ballCamIndicator, changed,
          "Show an indicator while ball cam is active.");
    check("Ball Arrow", &c.ballArrow, changed,
          "Draw an arrow pointing at the ball while in car cam (Rocket League's 'Ball Arrow').");
    check("Ball Floor Projection", &c.ballFloorProjection, changed,
          "Project the ball's position onto the ground as a shadow/marker. "
          "The marker carries an inner circle as a height cue - it opens up "
          "as the ball nears the floor and shrinks to a dot the higher the "
          "ball goes (Rocket League's ball indicator).");
    check("Flip Reset Indicator", &c.flipResetIndicator, changed,
          "Rocket League's flip reset indicator: a glowing white hollow disc "
          "that flashes under your car when you earn a reset off the BALL (all "
          "four wheels planted on it in mid-air). It expands, pulses outwards "
          "and fades away in ~180 ms. Resets taken off the wall or ceiling "
          "never show it.");
    check("Mouse Swivel", &c.mouseSwivel, changed,
          "Let the mouse swivel the camera while the settings menu is closed.");

    sliderF("Mouse Sensitivity", &c.mouseSens, 1.0f, 100.0f, "%.0f", changed, entryOpen,
            "How much mouse movement swivels the camera. Rocket League: 1 - 100.");
}

void drawControlsTab(ControlSettings& c, bool& changed, bool& entryOpen) {
    sliderF("Steering Sensitivity", &c.steerSens, 0.10f, 10.0f, "%.2f", changed, entryOpen,
            "Scales stick steering input (keys are never scaled). Rocket League's "
            "slider runs 1.00 - 10.00 (default 1.00); ours drops to 0.10 for "
            "finer-than-Rocket-League control.");
    sliderF("Aerial Sensitivity", &c.aerialSens, 0.10f, 10.0f, "%.2f", changed, entryOpen,
            "Scales pitch, yaw and air-roll stick input while airborne (keys are "
            "never scaled). Rocket League's slider runs 1.00 - 10.00 (default "
            "1.00); ours drops to 0.10 for finer-than-Rocket-League control.");
    sliderF("Controller Deadzone", &c.deadzone, 0.0f, 0.75f, "%.2f", changed, entryOpen,
            "Stick input inside the deadzone is neutral. Rocket League: 0.00 - 0.75 (default 0.20, patch v1.74).");
    sliderF("Dodge Deadzone", &c.dodgeDeadzone, 0.10f, 1.0f, "%.2f", changed, entryOpen,
            "How far the stick must move with jump to dodge instead of double-jumping. "
            "Rocket League: 0.10 - 1.00 (default 0.80, patch v1.74); applied to the car's dodgeDeadzone.");

    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Deadzone Shape");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(
            "Rocket League's Deadzone Shape: how far the stick must move, and how "
            "the deflection is rescaled past it. RL's default is Cross.\n\n"
            "Cross - a circular boundary with RL's inner cross: each axis is "
            "deadzoned on its own first (near-axis pushes snap to pure up/down/"
            "left/right), then the surviving vector is rescaled radially. Diagonals "
            "never outrun straight pushes.\n"
            "Square - each axis is deadzoned and rescaled separately, so the input "
            "stretches out to the square's corners and diagonals reach full throw.\n"
            "Circle - a radial deadzone without the inner cross: direction kept and "
            "output capped, so diagonals stay on the circle.");
    ImGui::SameLine();
    if (ImGui::RadioButton("Cross", c.deadzoneShape == DeadzoneCross)) {
        c.deadzoneShape = DeadzoneCross;
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Square", c.deadzoneShape == DeadzoneSquare)) {
        c.deadzoneShape = DeadzoneSquare;
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Circle", c.deadzoneShape == DeadzoneCircle)) {
        c.deadzoneShape = DeadzoneCircle;
        changed = true;
    }

    // Live scale diagrams: dead / axis-snap region (white) and a grid of
    // sample stick positions (gray) drawn to where they map after the
    // deadzone (blue).
    int shape = c.deadzoneShape;
    deadzoneDiagram("##dzCross", "Cross", DeadzoneCross, c.deadzone, &shape,
                    changed,
                    "Cross: a circular boundary with the same inner cross - "
                    "near-axis components snap to the axis, while diagonals stay "
                    "on the circle and never outrun straight pushes.");
    ImGui::SameLine();
    deadzoneDiagram("##dzSquare", "Square", DeadzoneSquare, c.deadzone, &shape,
                    changed,
                    "Square: each axis is deadzoned and rescaled separately, so "
                    "diagonals stretch out to the square's corners and reach full "
                    "throw.");
    ImGui::SameLine();
    deadzoneDiagram("##dzCircle", "Circle", DeadzoneCircle, c.deadzone, &shape,
                    changed,
                    "Circle: a radial deadzone - direction kept and the output "
                    "capped, so diagonals never outrun straight pushes.");
    c.deadzoneShape = shape;
    ImGui::TextDisabled("White = deadzone / axis snap; gray = stick input, blue = what the car gets.");

    check("Controller Vibration", &c.vibration, changed,
          "Rumble on boost activation, ball impacts and hard landings (requires a "
          "gamepad). Rocket League ships with vibration ON.");
}

void drawFreeplayTab(FreeplaySettings& f, bool& changed, bool& entryOpen) {
    static const char* kPresets[] = {
        resetShotPresetName(0), resetShotPresetName(1), resetShotPresetName(2),
        resetShotPresetName(3), resetShotPresetName(4), resetShotPresetName(5),
    };

    sliderF("Game Speed", &f.gameSpeed, 0.0f, 150.0f, "%.0f%%", changed, entryOpen,
            "How fast the simulation runs: 0% freezes the car and ball for a "
            "setup, 50% is half speed for learning mechanics, 100% is normal, "
            "150% is the ceiling. The camera keeps swiveling either way.");

    sliderF("Launch Ball Speed", &f.launchSpeed, 1000.0f, 5000.0f, "%.0f uu/s", changed, entryOpen,
            "Speed of the ball when 'Launch Ball' is pressed. The ball is fired "
            "from wherever it already is - it is never teleported back to the "
            "middle of the field.");
    sliderF("Launch Angle", &f.launchAngle, -90.0f, 90.0f, "%.0f deg", changed, entryOpen,
            "Angle of the launched ball: 0 = straight downfield, 90 = straight "
            "up, negative = angled back down.");

    check("Unlimited Boost", &f.unlimitedBoost, changed,
          "When ticked, boost never drains while held. When unticked, holding "
          "boost burns it at Rocket League's real rate (33.3 per second, so a "
          "full tank lasts 3 seconds).");
    sliderF("Refill Amount", &f.refillAmount, 0.0f, 100.0f, "%.0f", changed, entryOpen,
            "How much boost the Refill Boost hotkey puts in the tank (0 - 100). "
            "Default key: F / D-Pad Up.");

    int preset = f.resetShotPreset;
    comboIndex("Reset Shot", &preset, 6, kPresets, changed,
               "Where 'Reset Shot' teleports the car; the ball is always reset "
               "to the middle of the field.");
    f.resetShotPreset = preset;
}

void drawAimTab(AimTabState& aim, AimSettings& aimSettings, bool& changed,
                bool& entryOpen, bool mapLoaded) {
    ImGui::TextWrapped(
        "CoCo's Aim training, normal mode: a bright-green square target sits on "
        "a solid panel that covers almost the whole end wall. By default a ball "
        "drops from just under the ceiling a little over a quarter pitch away, "
        "and you start just ahead of midfield.");
    ImGui::TextWrapped(
        "Hit the green square to extend your streak. A miss resets the streak "
        "to 0 and respawns the SAME target so you can retake the shot.");

    ImGui::SeparatorText("Options");
    sliderF("Target Size", &aimSettings.targetSize, kAimTargetSizeMin,
            kAimTargetSizeMax, "%.0f%%", changed, entryOpen,
            "Scale of the green target square relative to the default "
            "300x300 uu target. Larger targets are easier to hit.");
    sliderF("Spawn Height", &aimSettings.spawnHeight, 0.0f, kAimMaxSpawnHeight,
            "%.0f uu", changed, entryOpen,
            "Height of the ball's center above its resting position on the "
            "floor when each attempt starts. 0 = resting on the floor; the "
            "maximum is the original drop from just under the ceiling.");

    ImGui::Separator();

    if (aim.active) {
        ImGui::TextColored(ImVec4(0.45f, 1.0f, 0.45f, 1.0f), "Aim Trainer active");
        ImGui::Text("Streak: %d", aim.streak);
        ImGui::SameLine(150.0f);
        ImGui::Text("Best: %d", aim.best);
        ImGui::Text("Hits: %d / %d", aim.hits, aim.attempts);
        ImGui::SameLine(150.0f);
        const int acc = aim.attempts > 0 ? (aim.hits * 100 + aim.attempts / 2) / aim.attempts : 0;
        ImGui::Text("Accuracy: %d%%", acc);

        if (ImGui::Button("Retake Current Shot")) aim.resetRequest = true;
        ImGui::SameLine();
        if (ImGui::Button("Stop / Back to Freeplay")) aim.stopRequest = true;
    } else {
        if (ImGui::Button("Start Aim Trainer")) aim.startRequest = true;
        ImGui::SameLine();
        ImGui::TextDisabled("Target stays the same after a miss.");
    }

    if (mapLoaded && !aim.active)
        ImGui::TextDisabled("Starting will unload the current custom map.");

    ImGui::Separator();
    ImGui::TextUnformatted("Controls");
    ImGui::BulletText("Drive, boost and hit the ball into the green square.");
    ImGui::BulletText("Reset Shot re-arms the current attempt.");
    ImGui::BulletText("Launch Ball / Take Possession are disabled while active.");
}

void drawAirTab(AirTabState& air, FreeplaySettings& f, bool& changed, bool& entryOpen,
                bool mapLoaded) {
    ImGui::TextWrapped(
        "A flat arena with no walls or ceiling. The ball is placed about two "
        "car lengths ahead and launched with the same speed and angle as "
        "freeplay. The clock starts on your first touch and stops when the "
        "ball hits the floor or touches you while you are on the floor.");
    ImGui::TextWrapped(
        "Mid-air touches are part of the air dribble and keep the run alive; "
        "the best time is tracked for the current session.");

    ImGui::Separator();

    if (air.active) {
        if (air.phase == 0)
            ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.35f, 1.0f),
                               "Waiting for the first touch");
        else if (air.phase == 1)
            ImGui::TextColored(ImVec4(0.45f, 1.0f, 0.45f, 1.0f), "Run in progress");
        else
            ImGui::TextColored(ImVec4(0.85f, 0.88f, 0.95f, 1.0f), "Run finished");

        ImGui::Text("Time: %.2f s", air.time);
        ImGui::SameLine(170.0f);
        ImGui::Text("Session best: %.2f s", air.best);
        if (air.phase == 2) {
            ImGui::TextDisabled(air.stopReason == 2
                                    ? "Ended: ball touched you while you were on the floor"
                                    : "Ended: ball hit the floor");
        }

        if (ImGui::Button("Relaunch")) air.restartRequest = true;
        ImGui::SameLine();
        if (ImGui::Button("Stop / Back to Freeplay")) air.stopRequest = true;
    } else {
        if (ImGui::Button("Start Air Dribble Challenge")) air.startRequest = true;
        ImGui::SameLine();
        ImGui::TextDisabled("Best time is tracked for this session.");
        if (mapLoaded)
            ImGui::TextDisabled("Starting will unload the current custom map.");
    }

    ImGui::Separator();
    ImGui::TextUnformatted("Launch settings (shared with Freeplay)");
    sliderF("Launch Ball Speed", &f.launchSpeed, 1000.0f, 5000.0f, "%.0f uu/s",
            changed, entryOpen,
            "Speed given to the challenge ball. Also used by freeplay Launch Ball.");
    sliderF("Launch Angle", &f.launchAngle, -90.0f, 90.0f, "%.0f deg",
            changed, entryOpen,
            "Angle of the challenge launch: 0 = flat downfield, 90 = straight up.");

    ImGui::Separator();
    ImGui::TextUnformatted("Controls");
    ImGui::BulletText("Reset Shot or Launch Ball relaunches the challenge.");
    ImGui::BulletText("The clock stops on the floor or a grounded car touch.");
    ImGui::BulletText("Mid-air touches do not stop the clock.");
}

void drawCarControlTab(CarControlTabState& cc, CarControlSettings& cfg, bool& changed,
                       bool& entryOpen, bool mapLoaded) {
    ImGui::TextWrapped(
        "TKO-style directional car control practice. Your car hangs in mid-air "
        "while ghost cars fly in from downfield with a random orientation. "
        "Rotate to match the ghost before it reaches you - your score is how "
        "close your orientation is to its orientation.");
    ImGui::TextWrapped(
        "The optional overlay shows the recommended left-stick push, which "
        "directional air roll to hold, and how hard to hold it.");

    ImGui::Separator();

    if (cc.active) {
        if (cc.phase == 2)
            ImGui::TextColored(ImVec4(0.45f, 1.0f, 0.45f, 1.0f),
                               "Session complete");
        else
            ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f), "Trainer active");

        ImGui::Text("Round %d / %d", cc.round, cc.rounds);
        ImGui::SameLine(150.0f);
        ImGui::Text("Passed: %d", cc.passed);
        ImGui::Text("Live match: %.0f%% (%.1f deg off)", cc.liveScore, cc.liveAngle);
        ImGui::Text("Last: %.0f%% (%.1f deg)  %s", cc.lastScore, cc.lastAngle,
                    cc.lastResult == 0 ? "" : (cc.lastPass ? "PASS" : "FAIL"));
        ImGui::SameLine(280.0f);
        ImGui::Text("Best: %.0f%%", cc.bestScore);
        if (cc.attempts > 0)
            ImGui::Text("Average: %.0f%% over %d attempt(s)", cc.average, cc.attempts);

        if (ImGui::Button("Restart Session")) cc.restartRequest = true;
        ImGui::SameLine();
        if (ImGui::Button("Stop / Back to Freeplay")) cc.stopRequest = true;
    } else {
        if (ImGui::Button("Start Car Control Trainer")) cc.startRequest = true;
        ImGui::SameLine();
        ImGui::TextDisabled("Ghosts fly at you; match their orientation.");
        if (mapLoaded)
            ImGui::TextDisabled("Starting will unload the current custom map.");
    }

    ImGui::Separator();
    ImGui::TextUnformatted("Session settings");

    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Rounds");
    ImGui::SameLine();
    ImGui::PushItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##ccRounds", &cfg.rounds, 1, 50, "%d",
                         ImGuiSliderFlags_AlwaysClamp))
        changed = true;
    if (typedValuePopup("##ccRounds", &cfg.rounds, 1, 50, entryOpen)) changed = true;
    ImGui::PopItemWidth();
    ImGui::SetItemTooltip(
        "How many ghosts to face. A pass advances to the next round; a fail "
        "advances only when 'Repeat Latest Fail' is off.");

    sliderF("Approach Speed", &cfg.approachSpeed, 400.0f, 6000.0f, "%.0f uu/s",
            changed, entryOpen,
            "How fast the ghost covers the approach. Lower is slower and easier "
            "to read; higher leaves less time to rotate.");

    sliderF("Minimum Pass Score", &cfg.minPassScore, 0.0f, 100.0f, "%.0f%%",
            changed, entryOpen,
            "Orientation match needed for a round to count as a pass. 100% is a "
            "perfect match, 0% accepts anything. The score is 100% minus 100/180 "
            "of the angle between the two car orientations.");

    check("Repeat Latest Fail Until Success", &cfg.repeatFail, changed,
          "When a ghost is missed, the same orientation comes back until you "
          "pass it instead of moving on to a new random one.");

    check("Show Control Guidance", &cfg.showGuidance, changed,
          "Draw the recommended left-stick direction and directional air roll "
          "direction/strength while the trainer is active.");

    static const char* kGuideModes[] = {"Standard (stick + DAR)",
                                        "Reactive (stick only)"};
    comboIndex("Guidance Mode", &cfg.guidanceMode, 2, kGuideModes, changed,
               "Standard suggests the shortest rotation with both stick and "
               "DAR. Reactive never suggests DAR; it suggests only the left "
               "stick, reacting to the directional air roll you are holding.");

    static const char* kDarSides[] = {"Both directions", "Left only", "Right only"};
    comboIndex("DAR Side", &cfg.darSide, 3, kDarSides, changed,
               "Restrict the DAR hint to one directional air roll key. 'Both' "
               "hints whichever direction the shortest rotation needs. Used "
               "in Standard guidance mode.");

    // kCcSpawnDistance - kCcContactAhead in sim.cpp: the ghost scores about
    // one car length in front of the player.
    const float travel = 4840.0f / std::max(1.0f, cfg.approachSpeed);
    ImGui::TextDisabled("At %.0f uu/s each ghost takes %.2f s to arrive.",
                        cfg.approachSpeed, travel);

    ImGui::Separator();
    ImGui::TextUnformatted("Controls");
    ImGui::BulletText("Pitch / yaw / air roll normally to match the ghost.");
    ImGui::BulletText("Jump, throttle and boost are disabled while suspended.");
    ImGui::BulletText("Reset Shot restarts the whole session.");
    ImGui::BulletText("Launch Ball / Take Possession are disabled while active.");
}

void drawGarageTab(FreeplaySettings& f, bool& changed, bool& entryOpen) {
    static const char* kCarBodies[] = {"Fennec (Octane hitbox)", "Dominus"};
    int car = f.carBody;
    comboIndex("Car Body", &car, 2, kCarBodies, changed,
               "Chassis the game spawns. Each body drives on its real Rocket "
               "League hitbox (Fennec on Octane's, the Dominus on its own, "
               "longer and flatter). Switching respawns the car at kickoff.");
    f.carBody = car;
    if (f.carBody == 0)
        check("Detailed Fennec Model", &f.detailedFennec, changed,
              "On: use the local detailed Fennec mesh and diffuse maps. Off: "
              "use the included low-poly Fennec STL. The Octane hitbox and "
              "default wheels are unchanged.");
    check("Detailed Ball Model", &f.detailedBall, changed,
          "On: use the local ball mesh with its matching atlas UVs and diffuse "
          "texture. Off: use a low-poly UV sphere with a procedural texture.");
    if (ImGui::ColorEdit3("Finish Color", f.carFinishColor.data(),
                          ImGuiColorEditFlags_PickerHueWheel))
        changed = true;
    ImGui::SetItemTooltip(
        "Choose any RGB color for the car's outer finish.");
    if (ImGui::ColorEdit3("Inner Color", f.carInnerColor.data(),
                          ImGuiColorEditFlags_PickerHueWheel))
        changed = true;
    ImGui::SetItemTooltip(
        "Choose any RGB color for the separate chassis/inner geometry. "
        "Currently visible on the detailed Fennec.");
    sliderF("Finish Metallic", &f.carFinishMetallic, 0.0f, 1.0f, "%.2f",
            changed, entryOpen,
            "Metallic work-flow for the outer finish. 0 = painted dielectric, "
            "1 = bare metal whose reflections take on the finish color.");
    sliderF("Finish Roughness", &f.carFinishRoughness, 0.0f, 1.0f, "%.2f",
            changed, entryOpen,
            "Surface roughness of the outer finish. 0 = mirror smooth with "
            "sharp reflections, 1 = fully matte.");
    sliderF("Inner Metallic", &f.carInnerMetallic, 0.0f, 1.0f, "%.2f",
            changed, entryOpen,
            "Metallic work-flow for the inner/chassis paint. 0 = painted "
            "dielectric, 1 = bare metal.");
    sliderF("Inner Roughness", &f.carInnerRoughness, 0.0f, 1.0f, "%.2f",
            changed, entryOpen,
            "Surface roughness of the inner/chassis paint. 0 = mirror smooth, "
            "1 = fully matte.");
}

void drawToolsTab(MiscSettings& m, bool& changed, bool& entryOpen) {
    (void)entryOpen;
    ImGui::SeparatorText("Ball Target Area");
    check("Show Circle", &m.ballTargetArea, changed,
          "Draw a hot-pink latitude circle around the ball at the chosen "
          "height. The near half is solid and the far half is dimmed, so the "
          "ring reads as wrapping the ball.");
    ImGui::BeginDisabled(!m.ballTargetArea);
    sliderF("Y Level", &m.ballTargetY, -1.0f, 1.0f, "%.2f", changed, entryOpen,
            "Height of the circle as a fraction of the ball radius. "
            "0 = equator, -1 = south pole (a dot), +1 = north pole.");
    if (std::fabs(m.ballTargetY) < 0.005f)
        ImGui::TextDisabled("Equator");
    else if (m.ballTargetY <= -0.995f)
        ImGui::TextDisabled("South pole (dot)");
    else if (m.ballTargetY >= 0.995f)
        ImGui::TextDisabled("North pole (dot)");
    else
        ImGui::TextDisabled("%.0f%% of the radius %s the equator",
                            std::fabs(m.ballTargetY) * 100.0f,
                            m.ballTargetY < 0.0f ? "below" : "above");
    check("Show Hit Marker", &m.hitMarker, changed,
          "Flash a cross where the car touches the ball. Contacts below the "
          "circle's Y level are green; contacts at or above it are red. The "
          "marker belongs to the ring tool and only appears while the circle "
          "is shown.");
    ImGui::EndDisabled();

    ImGui::SeparatorText("Performance");
    check("Show FPS Counter", &m.showFps, changed,
          "Show a small frame-rate readout in the top-right corner while you "
          "play. The full stats overlay (F3) keeps its own FPS line.");

    ImGui::SeparatorText("Joystick Visualization");
    check("Show Visualization", &m.stickOverlay, changed,
          "BakkesMod-style joystick visualization (bakkesplugins.com/plugin/516) "
          "in the bottom-left corner: a square for the stick's full range with a "
          "trail of your most recent left-stick OUTPUT - the value after the "
          "deadzone shape is applied, i.e. what the car actually receives - as "
          "square points joined by thin lines. Square can reach the square's "
          "corners; Cross and Circle stay inside radius 1. Points are "
          "green while the output is neutral (deadzone); the newest is larger. "
          "It also shows while the menu is open, so you can tune the deadzone "
          "against it live.");

    ImGui::BeginDisabled(!m.stickOverlay);
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Number of Inputs to Visualize");
    ImGui::SameLine();
    ImGui::PushItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##stickTrail", &m.stickTrail, 20, 400, "%d",
                         ImGuiSliderFlags_AlwaysClamp))
        changed = true;
    if (typedValuePopup("##stickTrail", &m.stickTrail, 20, 400, entryOpen))
        changed = true;
    ImGui::PopItemWidth();
    ImGui::SetItemTooltip("How many recent inputs the trail keeps (sampled at "
                          "120 Hz). Right-click the slider to type the value in.");

    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Visualization Size");
    ImGui::SameLine();
    ImGui::PushItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##stickSize", &m.stickOverlaySize, 150, 600, "%d px",
                         ImGuiSliderFlags_AlwaysClamp))
        changed = true;
    if (typedValuePopup("##stickSize", &m.stickOverlaySize, 150, 600, entryOpen))
        changed = true;
    ImGui::PopItemWidth();
    ImGui::SetItemTooltip("Size of the overlay square. Right-click the slider "
                          "to type the value in.");
    ImGui::EndDisabled();

    ImGui::TextDisabled(
        "White points = outside the deadzone, green = inside it.\n"
        "The square border is full stick deflection; the newest input is larger.\n"
        "Plotted values are post-deadzone: Square can reach the corners.");
}

void drawGraphicsTab(GraphicsSettings& g, bool& changed, bool& entryOpen) {
    check("VSync", &g.vsync, changed,
          "Synchronize frames to the display refresh rate.");

    // FPS limit: 0 means unlimited (called out under the slider).
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("FPS Limit");
    ImGui::SameLine();
    ImGui::PushItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##FPS Limit", &g.fpsCap, 0, 360, "%d", ImGuiSliderFlags_AlwaysClamp))
        changed = true;
    if (typedValuePopup("##FPS Limit", &g.fpsCap, 0, 360, entryOpen)) changed = true;
    ImGui::PopItemWidth();
    ImGui::SetItemTooltip("Cap the frame rate (0 = unlimited, 1 - 360). "
                          "Right-click the slider to type the value in.");
    if (g.fpsCap == 0) ImGui::TextDisabled("Unlimited");

    ImGui::SeparatorText("Visual Effects");
    check("Contact Sparks", &g.contactSparks, changed,
          "Explode bright sparks outward from the contact point whenever the "
          "ball touches the car.");
    check("Flip Corner Streaks", &g.flipStreaks, changed,
          "Emit short semi-opaque streaks from the car's four corners while "
          "the car is flipping.");

    static const char* kMsaa[] = {"Off", "4x", "8x"};
    int msaaIdx = (g.msaa == 4) ? 1 : (g.msaa == 8) ? 2 : 0;
    comboIndex("MSAA", &msaaIdx, 3, kMsaa, changed,
               "Multisample anti-aliasing on edges.");
    g.msaa = (msaaIdx == 1) ? 4 : (msaaIdx == 2) ? 8 : 0;
    ImGui::TextDisabled("MSAA changes require restarting the game to take effect.");

    sliderF("Wall Opacity", &g.wallOpacity, 0.0f, 1.0f, "%.2f", changed, entryOpen,
            "Opacity of the arena walls and ceiling (Rocket League keeps them "
            "see-through), so you can always see the car and ball through them. "
            "0 = invisible, 1 = solid. Default 0.30.");

    check("Show Hitboxes", &g.showHitboxes, changed,
          "Outline the physics hitboxes: an oriented box around the car "
          "(the exact Octane hitbox) and a sphere around the ball.");
}

void drawBindingsTab(Settings& settings, InputSystem& input, bool& changed) {
    // The InputSystem owns the live bindings (it performs capture/clear), so
    // pull its state back into Settings whenever it differs. This also picks
    // up a capture that completed between two calls to draw().
    auto sync = [&] {
        if (input.bindings().binds != settings.binds.binds) {
            settings.binds = input.bindings();
            changed = true;
        }
    };
    sync();

    const bool capturing = input.capturing();
    const Action capAction = input.captureAction();
    const int capSlot = input.captureSlot();

    ImGui::TextDisabled(
        "Click a binding to re-bind it, x removes it, + adds another. Esc cancels a capture. "
        "Stick directions can be bound too (e.g. LS Left -> Steer Left, or RS Down -> Boost); "
        "binding a stick direction claims that whole axis, so it stops doing its default "
        "steering/swivel job - bind the other direction as well to keep both.");

    for (int i = 0; i < (int)Action::COUNT_; i++) {
        const Action a = (Action)i;
        ImGui::PushID(i);

        const bool isCapRow = capturing && capAction == a;

        // Snapshot this row: clearBinding() below mutates the real vector.
        BindList row = settings.binds.get(a);

        // ---- header line: action name + optional "Clear all"
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(actionName(a));

        if (!row.empty()) {
            ImGui::SameLine();
            ImGui::PushID("clear");
            ImGui::BeginDisabled(capturing);   // no mutations while capturing
            if (ImGui::SmallButton("Clear all")) {
                // index into the snapshot; erase from the back so slots stay valid
                for (int s = (int)row.size() - 1; s >= 0; s--) input.clearBinding(a, s);
                sync();
                row.clear();
            }
            ImGui::EndDisabled();
            ImGui::PopID();
        }

        // An unbound menu action still reads Esc (InputSystem::actionRaw), so
        // say so rather than let the empty row look like the menu is gone.
        if (row.empty() && a == Action::Pause) {
            ImGui::SameLine();
            ImGui::TextDisabled("(unbound - Esc still opens the menu)");
        }

        // ---- binding buttons (next line)
        int removeSlot = -1;      // at most one of these fires per frame
        int recaptureSlot = -1;
        bool append = false;
        bool placeholderShown = false;

        for (int s = 0; s < (int)row.size(); s++) {
            ImGui::PushID(s);
            if (isCapRow && capSlot == s) {
                capturePlaceholder();           // re-binding this exact slot
                placeholderShown = true;
            } else {
                ImGui::BeginDisabled(capturing);
                const std::string lbl = InputSystem::describe(row[s]);
                if (ImGui::Button(lbl.c_str())) recaptureSlot = s;
                ImGui::SetItemTooltip("Click to re-bind this input.");
                ImGui::SameLine(0.0f, 2.0f);
                if (ImGui::SmallButton("x")) removeSlot = s;
                ImGui::SetItemTooltip("Remove this binding.");
                ImGui::SameLine(0.0f, 6.0f);
                ImGui::EndDisabled();
            }
            ImGui::PopID();
        }

        if (!placeholderShown) {
            if (isCapRow) {
                capturePlaceholder();           // appending a new binding (or stale slot)
            } else {
                ImGui::PushID("add");
                ImGui::BeginDisabled(capturing);
                if (ImGui::SmallButton("+")) append = true;
                ImGui::SetItemTooltip("Add another binding for this action.");
                ImGui::EndDisabled();
                ImGui::PopID();
            }
        }

        // ---- apply at most one mutation this frame (index came from the snapshot)
        if (removeSlot >= 0) {
            input.clearBinding(a, removeSlot);
            sync();
        } else if (recaptureSlot >= 0) {
            input.beginCapture(a, recaptureSlot);
        } else if (append) {
            input.beginCapture(a, -1);
        }

        ImGui::PopID();
    }
}

void drawSoundTab(SoundSettings& s, bool& changed, bool& entryOpen) {
    auto volumeRow = [&](const char* label, float* v, const char* tip) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(label);
        ImGui::SameLine();
        ImGui::PushItemWidth(-FLT_MIN);
        const std::string id = std::string("##Sound") + label;
        float pct = *v * 100.0f;
        if (ImGui::SliderFloat(id.c_str(), &pct, 0.0f, 100.0f, "%.0f%%",
                               ImGuiSliderFlags_AlwaysClamp)) {
            *v = pct / 100.0f;
            changed = true;
        }
        if (typedValuePopup(id.c_str(), &pct, 0.0f, 100.0f, entryOpen)) {
            *v = pct / 100.0f;
            changed = true;
        }
        ImGui::PopItemWidth();
        if (tip)
            ImGui::SetItemTooltip("%s\n\nRight-click the slider to type the value in.",
                                  tip);
    };

    ImGui::SeparatorText("Master");
    volumeRow("Master Volume", &s.volume,
              "Master volume applied to the final mix of every sound effect.");

    ImGui::SeparatorText("Mixer");
    volumeRow("Menu & UI", &s.menu,
              "Menu open/close beeps and settings click blips.");
    volumeRow("Boost", &s.boost, "The persistent boost flame loop.");
    volumeRow("Engine", &s.engine, "The persistent engine hum loop.");
    volumeRow("Ball Contact", &s.ballHit,
              "Thuds when the car touches the ball.");
    volumeRow("Ball Surface", &s.ballSurface,
              "Thuds when the ball hits the floor, walls or ceiling.");
    volumeRow("Jump", &s.jump, "Ground jumps and double jumps.");
    volumeRow("Flip", &s.flip, "Flip / dodge whooshes.");
    volumeRow("Flip Reset", &s.flipReset,
              "The ping played when a flip reset is earned off the ball.");
    volumeRow("Supersonic", &s.supersonic,
              "The whoosh played on reaching maximum car speed.");

    ImGui::TextDisabled(
        "Every sound and sound interaction has its own mixer level above. "
        "Right-click a slider to type an exact percentage.");
}

void drawResetTab(Settings& settings, InputSystem& input, bool& changed) {
    ImGui::TextWrapped("Restore every setting to its Rocket League-style default.");
    if (ImGui::Button("Reset All to Defaults")) {
        Settings fresh;                    // defaults for camera/controls/bindings
        settings = fresh;
        input.setBindings(settings.binds);
        input.cancelCapture();
        changed = true;
    }
    ImGui::TextWrapped(
        "Note: this also resets bindings to the default keyboard/mouse + gamepad layout. "
        "VSync and MSAA are re-applied after closing this menu.");
}

} // namespace

// ------------------------------------------------------------------------ draw

bool SettingsUI::draw(Settings& settings, InputSystem& input, bool* pOpen, MapTabState& map,
                      AimTabState& aim, AirTabState& air, CarControlTabState& carControl) {
    anyChanged = false;
    bool& changed = anyChanged;
    // Recomputed every frame by whichever popup is up, so a closed menu or a
    // closed popup reports false and cannot leave Escape permanently dead.
    bool& entryOpen = valueEntryOpen_;

    ImGui::SetNextWindowSize(ImVec2(620.0f, 720.0f), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Settings", pOpen, ImGuiWindowFlags_NoCollapse)) {
        ImGui::End();
        valueEntryOpen_ = false;
        return anyChanged;
    }

    if (ImGui::BeginTabBar("SettingsTabs")) {
        if (ImGui::BeginTabItem("Camera")) {
            ImGui::PushID("Camera");
            drawCameraTab(settings.cam, changed, entryOpen);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Controls")) {
            ImGui::PushID("Controls");
            drawControlsTab(settings.ctrl, changed, entryOpen);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Garage")) {
            ImGui::PushID("Garage");
            drawGarageTab(settings.freeplay, changed, entryOpen);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Freeplay")) {
            ImGui::PushID("Freeplay");
            drawFreeplayTab(settings.freeplay, changed, entryOpen);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Aim Trainer")) {
            ImGui::PushID("Aim Trainer");
            drawAimTab(aim, settings.aim, changed, entryOpen, map.loaded);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Air Dribble")) {
            ImGui::PushID("Air Dribble");
            drawAirTab(air, settings.freeplay, changed, entryOpen, map.loaded);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Car Control")) {
            ImGui::PushID("Car Control");
            drawCarControlTab(carControl, settings.carControl, changed, entryOpen,
                              map.loaded);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Map", nullptr,
                                selectMapTab ? ImGuiTabItemFlags_SetSelected : 0)) {
            selectMapTab = false;
            ImGui::PushID("Map");
            drawMapTab(map, changed);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Graphics")) {
            ImGui::PushID("Graphics");
            drawGraphicsTab(settings.gfx, changed, entryOpen);
            drawArenaGraphicsSection(settings.gfx, changed);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Sound")) {
            ImGui::PushID("Sound");
            drawSoundTab(settings.sound, changed, entryOpen);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Bindings")) {
            ImGui::PushID("Bindings");
            drawBindingsTab(settings, input, changed);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Tools")) {
            ImGui::PushID("Tools");
            drawToolsTab(settings.misc, changed, entryOpen);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Reset")) {
            ImGui::PushID("Reset");
            drawResetTab(settings, input, changed);
            ImGui::PopID();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }

    ImGui::End();
    return anyChanged;
}

// ------------------------------------------------------------------- Map tab

namespace {

bool hasExtension(const std::string& name,
                  std::initializer_list<const char*> extensions) {
    const size_t dot = name.find_last_of('.');
    if (dot == std::string::npos) return false;
    std::string ext = name.substr(dot + 1);
    for (char& c : ext) c = (char)std::tolower((unsigned char)c);
    for (const char* allowed : extensions) {
        if (ext == allowed) return true;
    }
    return false;
}

bool isMapExt(const std::string& name) {
    return hasExtension(name, {"udk", "upk"});
}

bool isSkyboxExt(const std::string& name) {
    return hasExtension(name, {"hdr", "png", "jpg", "jpeg", "bmp", "tga",
                               "ppm", "pnm"});
}

// Populate a folder browser: ".." plus sorted subdirectories and accepted files.
template <typename AcceptFile>
void listBrowserRows(const std::string& dir, AcceptFile acceptFile,
                     std::vector<std::pair<std::string, bool>>& rows,
                     bool& error) {
    namespace fs = std::filesystem;
    std::error_code ec;
    rows.clear();
    error = false;

    std::vector<std::string> dirs, files;
    fs::directory_iterator it(dir, ec);
    if (ec) {
        error = true;
        return;
    }
    const fs::directory_iterator end;
    for (; it != end; it.increment(ec)) {
        if (ec) {
            error = true;
            return;
        }
        const std::string name = it->path().filename().string();
        if (name.empty() || name[0] == '.') continue;  // skips "." and ".."
        std::error_code tec;
        if (it->is_directory(tec)) {
            dirs.push_back(name);
        } else if (!tec && acceptFile(name)) {
            files.push_back(name);
        }
    }

    std::sort(dirs.begin(), dirs.end());
    std::sort(files.begin(), files.end());

    const fs::path cur = fs::path(dir).lexically_normal();
    if (cur.has_parent_path() && cur.parent_path() != cur)
        rows.emplace_back("..", true);
    for (const std::string& d : dirs) rows.emplace_back(d, true);
    for (const std::string& f : files) rows.emplace_back(f, false);
}

}  // namespace

void SettingsUI::refreshBrowse() {
    namespace fs = std::filesystem;
    std::error_code ec;

    if (browseDir_.empty()) {
        const char* first[] = {"downloaded_maps", "maps", "."};
        for (const char* c : first) {
            if (fs::is_directory(c, ec)) {
                browseDir_ = fs::absolute(c, ec).string();
                break;
            }
        }
        if (browseDir_.empty()) browseDir_ = fs::current_path(ec).string();
    }

    listBrowserRows(browseDir_, isMapExt, browseRows_, browseError_);
}

void SettingsUI::refreshSkyboxBrowse() {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (skyboxBrowseDir_.empty())
        skyboxBrowseDir_ = fs::current_path(ec).string();

    listBrowserRows(skyboxBrowseDir_, isSkyboxExt, skyboxBrowseRows_,
                    skyboxBrowseError_);
}

void SettingsUI::drawArenaGraphicsSection(GraphicsSettings& graphics,
                                          bool& changed) {
    ImGui::SeparatorText("Arena and Skybox");
    check("Improved Lighting", &graphics.improvedLighting, changed,
          "Enable five arena point lights with matte materials and subdued "
          "environment reflections on the grass, walls, roof and ball.");
    const bool grassTextureWasEnabled = graphics.grassTexture;
    check("Grass Texture", &graphics.grassTexture, changed,
          "Apply the field grass texture, normal bump map, and subtle height "
          "displacement to the floor only. Arena walls and outside geometry "
          "remain unchanged. Mutually exclusive with Semi-transparent Floor "
          "and Arena Project.");
    if (!grassTextureWasEnabled && graphics.grassTexture) {
        graphics.semiTransparentFloor = false;
        graphics.projectHdriOnArena = false;
    }
    const bool semiTransparentFloorWasEnabled = graphics.semiTransparentFloor;
    check("Semi-transparent Floor", &graphics.semiTransparentFloor, changed,
          "Draw the floor with the same opacity as the walls and ceiling, "
          "controlled by Wall Opacity. Mutually exclusive with Grass Texture "
          "and Arena Project.");
    if (!semiTransparentFloorWasEnabled && graphics.semiTransparentFloor) {
        graphics.grassTexture = false;
        graphics.projectHdriOnArena = false;
        changed = true;
    }
    check("Use Custom Skybox", &graphics.useSkyboxHdri, changed,
          "Use the selected equirectangular image as the background. Arena "
          "Project also projects its floor portion onto the arena floor.");
    if (graphics.useSkyboxHdri && !graphics.skyboxHdriPath.empty()) {
        const bool arenaProjectWasEnabled = graphics.projectHdriOnArena;
        check("Arena Project", &graphics.projectHdriOnArena, changed,
              "Project the floor portion of the selected HDRI onto the arena "
              "floor, fully opaque. The skybox remains the background. "
              "Mutually exclusive with Grass Texture and Semi-transparent Floor.");
        if (!arenaProjectWasEnabled && graphics.projectHdriOnArena) {
            graphics.grassTexture = false;
            graphics.semiTransparentFloor = false;
            changed = true;
        }
    }

    if (ImGui::Button("Choose Skybox Image")) {
        if (skyboxBrowseDir_.empty()) {
            std::error_code ec;
            if (!graphics.skyboxHdriPath.empty()) {
                const auto parent =
                    std::filesystem::path(graphics.skyboxHdriPath).parent_path();
                if (std::filesystem::is_directory(parent, ec))
                    skyboxBrowseDir_ = parent.string();
            }
            if (skyboxBrowseDir_.empty())
                skyboxBrowseDir_ = std::filesystem::current_path(ec).string();
        }
        refreshSkyboxBrowse();
        skyboxPickerOpen_ = true;
        ImGui::OpenPopup("Choose Skybox Image");
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear Skybox")) {
        graphics.skyboxHdriPath.clear();
        graphics.useSkyboxHdri = false;
        changed = true;
    }
    if (graphics.skyboxHdriPath.empty())
        ImGui::TextDisabled("No skybox image selected.");
    else
        ImGui::TextWrapped("Image: %s", graphics.skyboxHdriPath.c_str());
    if (graphics.useSkyboxHdri && graphics.skyboxHdriPath.empty())
        ImGui::TextDisabled("Choose an image to enable the custom skybox.");

    if (!ImGui::BeginPopupModal("Choose Skybox Image", &skyboxPickerOpen_,
                                ImGuiWindowFlags_AlwaysAutoResize))
        return;

    if (ImGui::SmallButton("Up")) {
        std::filesystem::path parent =
            std::filesystem::path(skyboxBrowseDir_).parent_path();
        if (parent.empty()) parent = std::filesystem::path(skyboxBrowseDir_).root_path();
        skyboxBrowseDir_ = parent.string();
        refreshSkyboxBrowse();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Refresh")) refreshSkyboxBrowse();
    ImGui::SameLine();
    ImGui::TextDisabled("%s", skyboxBrowseDir_.c_str());

    if (skyboxBrowseError_) {
        ImGui::TextColored(ImVec4(1, 0.45f, 0.42f, 1),
                           "Cannot read this folder.");
    }
    ImGui::BeginChild("##skyboxfiles", ImVec2(560, 280), true);
    for (size_t i = 0; i < skyboxBrowseRows_.size(); ++i) {
        const auto& [name, isDir] = skyboxBrowseRows_[i];
        ImGui::PushID(int(i));
        if (ImGui::Selectable(((isDir ? "> " : "") + name).c_str())) {
            const std::filesystem::path selected =
                std::filesystem::path(skyboxBrowseDir_) / name;
            if (isDir) {
                skyboxBrowseDir_ = selected.lexically_normal().string();
                refreshSkyboxBrowse();
            } else {
                std::error_code ec;
                const auto absolute = std::filesystem::absolute(selected, ec);
                graphics.skyboxHdriPath =
                    (ec ? selected : absolute).lexically_normal().string();
                graphics.useSkyboxHdri = true;
                changed = true;
                ImGui::CloseCurrentPopup();
            }
        }
        ImGui::PopID();
    }
    if (skyboxBrowseRows_.empty() && !skyboxBrowseError_)
        ImGui::TextDisabled("No supported panorama images in this folder.");
    ImGui::EndChild();
    if (ImGui::Button("Cancel")) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}

void SettingsUI::drawMapTab(MapTabState& map, bool& changed) {
    (void)changed;  // the Map tab changes nothing that needs saving
    if (browseDir_.empty()) refreshBrowse();

    // ---- status -------------------------------------------------------
    if (map.loading) {
        ImGui::TextColored(ImVec4(1.0f, 0.80f, 0.25f, 1.0f), "Loading %s ...",
                           map.loadingName.c_str());
    } else if (map.loaded) {
        ImGui::TextColored(ImVec4(0.45f, 0.90f, 0.55f, 1.0f), "Playing: %s",
                           map.loadedName.c_str());
    } else {
        ImGui::TextUnformatted("Default arena (no custom map)");
    }

    if (map.loaded && map.sessions > 0) {
        ImGui::AlignTextToFramePadding();
        ImGui::Text("Checkpoint %d / %d", map.session + 1, map.sessions);
        ImGui::SameLine();
        if (ImGui::SmallButton("< Previous")) map.cycleRequest -= 1;
        ImGui::SameLine();
        if (ImGui::SmallButton("Next >")) map.cycleRequest += 1;
        ImGui::TextDisabled("Launch Ball / Take Possession step through these too");
        if (map.derivedSessions > 0)
            ImGui::TextDisabled("%d of these come from the map's navigation points",
                                map.derivedSessions);
    } else if (map.loaded) {
        ImGui::TextDisabled("This map has no checkpoints; Reset Shot returns to the start.");
    }

    if (!map.error.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.45f, 0.42f, 1.0f));
        ImGui::TextWrapped("%s", map.error.c_str());
        ImGui::PopStyleColor();
    }

    ImGui::Separator();

    // ---- manual path entry -------------------------------------------
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Path:");
    ImGui::SameLine();
    // reserve room for whatever buttons follow on this row
    ImGui::PushItemWidth(map.loaded ? -196.0f : -92.0f);
    const bool enter =
        ImGui::InputText("##mappath", pathBuf_, sizeof(pathBuf_),
                         ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::PopItemWidth();
    ImGui::SameLine();

    bool doLoad = false;
    if (map.loading) {
        ImGui::PushStyleVar(ImGuiStyleVar_Alpha, 0.5f);
        ImGui::Button("Load");
        ImGui::PopStyleVar();
    } else if (ImGui::Button("Load") || (enter && pathBuf_[0] != '\0')) {
        doLoad = true;
    }
    if (doLoad) map.loadRequest = pathBuf_;

    if (map.loaded) {
        ImGui::SameLine();
        if (ImGui::Button("Default arena")) map.unloadRequest = true;
    }

    ImGui::Separator();

    // ---- browser ------------------------------------------------------
    if (ImGui::SmallButton("Up")) {
        std::filesystem::path p = std::filesystem::path(browseDir_).parent_path();
        if (p.empty()) p = "/";
        browseDir_ = p.string();
        refreshBrowse();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Refresh")) refreshBrowse();
    ImGui::SameLine();
    ImGui::TextDisabled("%s", browseDir_.c_str());

    if (browseError_) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.45f, 0.42f, 1.0f));
        ImGui::TextUnformatted("Cannot read this folder.");
        ImGui::PopStyleColor();
    }

    ImGui::BeginChild("##mapfiles", ImVec2(0, 230), true);
    for (size_t i = 0; i < browseRows_.size(); i++) {
        const std::string& name = browseRows_[i].first;
        const bool isDir = browseRows_[i].second;
        ImGui::PushID((int)i);
        const std::string label = (isDir ? "> " : "") + name;
        if (ImGui::Selectable(label.c_str(), false) && !map.loading) {
            const std::filesystem::path p = std::filesystem::path(browseDir_) / name;
            if (isDir) {
                browseDir_ = p.lexically_normal().string();
                refreshBrowse();
            } else {
                const std::string full = p.string();
                std::snprintf(pathBuf_, sizeof(pathBuf_), "%s", full.c_str());
                map.loadRequest = full;
            }
        }
        if (!isDir) ImGui::SetItemTooltip("Load this map");
        ImGui::PopID();
    }
    if (browseRows_.empty() && !browseError_)
        ImGui::TextDisabled("No .udk / .upk files in this folder.");
    ImGui::EndChild();
}
