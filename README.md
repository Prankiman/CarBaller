# Carballer

![](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)
![](https://img.shields.io/badge/SDL2-2.x-000000)
![](https://img.shields.io/badge/OpenGL-3.3-5586A4?logo=opengl&logoColor=white)
![](https://img.shields.io/badge/physics-RocketSim-E65628)
![](https://github.com/Prankiman/CarBaller/actions/workflows/build.yml/badge.svg)

<p align="center">
  <img src="docs/gameplay/carballer.gif" alt="Carballer gameplay demo" width="667">
</p>

**A minimal, offline Rocket League freeplay trainer.** Drive, flip, dribble and
shoot in a lightweight sandbox built on the open-source Rocket League physics
simulation — with a camera, settings and control feel tuned to match the real
game.

| Freeplay | Aim Trainer |
| :---: | :---: |
| <img src="docs/screenshots/freeplay.png" alt="Freeplay" width="600"> | <img src="docs/screenshots/aim-trainer.png" alt="Aim Trainer" width="600"> |

| Car Control Trainer | Air Dribble Challenge |
| :---: | :---: |
| <img src="docs/screenshots/car-control.png" alt="Car Control Trainer" width="600"> | <img src="docs/screenshots/air-dribble.png" alt="Air Dribble Challenge" width="600"> |

## Features

- **RL-faithful physics** — [RocketSim] car & ball simulation on the standard
  Octane hitbox; honest flip-canceling that never half-flips for you.
- **Rocket League camera** — ball cam / car cam, RL-accurate settings ranges
  (Liquipedia) with Psyonix v1.74 defaults, instant snap-back, mouse or key swivel.
- **Freeplay toolkit** — unlimited boost toggle or real Rocket League boost
  burn (33.3/s while boosting), a Refill Boost hotkey that tops the tank up to
  a configurable amount, launch the ball at any angle
  (−90°…+90°, straight up included) from wherever it already lies, dribble
  mode, Take Possession (drop the ball right in front of your car), Reset
  Shot presets (kickoff corners, midfield, aerial drop, goal line) and a
  0–150% game speed slider.
- **Aim Trainer** — a built-in recreation of CoCo's *Aim training* normal mode
  (**Settings → Aim Trainer**). A bright-green square target sits on a solid
  panel covering almost the whole end wall; the ball drops from just below the
  ceiling a little over a quarter pitch away and you start just ahead of
  midfield. The target size (100–400% of the default 300×300 square) and ball
  spawn height (from the original ceiling drop down to floor level) are
  adjustable. Hitting the square extends your streak, a miss
  resets it to zero and respawns the same target so you can retake the shot.
  Target hits and misses are tracked with best streak and accuracy, and the
  mode works on the default arena (loading it unloads any custom map).
- **Air Dribble Challenge** — a flat arena with no walls or ceiling (**Settings
  → Air Dribble**). The ball spawns about two car lengths ahead and is launched
  with the same speed and angle as freeplay. The clock at the top of the screen
  starts on your first touch and stops when the ball hits the floor or touches
  you while you're on the floor; mid-air touches keep the run alive. The best
  time is tracked for the session, and starting it unloads any custom map.
- **Car Control Trainer** — a TKO-style directional air-control drill
  (**Settings → Car Control**). Your car hangs in mid-air while ghost cars fly
  in from downfield with a random orientation; at contact your orientation is
  scored against the ghost's. Choose the number of rounds, how fast the ghosts
  approach, and the minimum score that counts as a pass, and optionally make a
  failed orientation repeat until you match it. A toggleable overlay shows the
  recommended left-stick push plus directional-air-roll direction and
  strength, derived from the live orientation error, or a reactive stick-only
  mode that reacts to the directional air-roll you are holding. When all
  rounds are done, a centred summary shows your average accuracy, best score
  and pass count until you restart.
- **Flip reset indicator** — Rocket League's thin glowing hollow disc under
  the car's underside when a reset is taken off the ball: over ~180 ms it
  expands from a point to its full diameter, then pulses outwards and fades
  away completely. Wall and ceiling resets grant the flip but never light it
  (toggle in Settings → Camera).
- **Audio mixer** — every sound and sound interaction has its own level in
  **Settings → Sound** (menu/UI, boost, engine, ball contact, ball surface
  impacts, jump, flip, flip reset and supersonic) alongside the master volume.
- **Visual effects** — toggleable contact sparks that burst from the car-ball
  contact point (including lighter corner, side and flat-roof touches, but not
  the sloped windshield/hood part of the roof) and semi-opaque streaks emitted
  from the car's four corners during a flip/dodge (**Settings → Graphics**).
- **See-through walls** — walls and ceiling stay glassy like RL, with a Wall
  Opacity slider (invisible → solid).
- **Training overlays** — **Settings → Tools** adds a hot-pink ball target
  circle at any latitude (equator down to a dot at the south pole), with an
  optional hit marker at the same level that flashes green for low ball
  contacts and red for high ones, an optional FPS counter, and the joystick
  visualization overlay.
- **Full rebinding UI** — keyboard, mouse and gamepad, including individual
  left/right stick directions.
- **Fennec body** — the printable [Thingiverse Fennec][fennec-thing] on the real
  Octane hitbox (procedural fallback included).
- **Custom maps** — load cooked Unreal Engine 3 maps (`.udk` / `.upk`) from
  **Settings → Map**: static meshes and the level's BSP brush model, collision
  (including car-only and ball-only blockers) and per-checkpoint car + ball
  spawn points, flat-shaded with no textures. Visibility and collision follow
  the game's own flags: editor-only decoration (`HiddenGame`) is not drawn,
  and scenery the real game renders but never blocks (signs, sky spheres)
  stays non-solid. Driving into a checkpoint's spawn
  marks it reached (a toast announces it) and Reset Shot sends car and ball
  back there.
  Checkpoints come from the map's own course logic, read statically out of
  its Kismet (never executed) — the workshop maps number their sections four
  different ways and all of them are understood: `SpawnLevel` sequences that
  bind a `PlayerSpawn`/`BallSpawn` pair per section, numbered
  `PlayerSpawnN`/`BallSpawnN` variables bound to spawn actors, the
  `CompareInt` dispatcher's ladder of `Teleport` destinations, and tagged
  `PlayerSpawnNN` markers — all merged into one section ordering. Ops that
  teleport the spawned ball attach its position to the section whose start it
  sits at, so Reset Shot and checkpoint cycling put both car and ball where
  the map intends. Maps that ship none of these get their checkpoints from
  the level's navigation points, so every map has some; each
  spawn is then checked against the map's own collision and moved onto ground
  a car can actually stand on (points over nothing are dropped, near-duplicates
  collapse into one). The HUD marks every checkpoint of the route, picking out
  the next one and showing how far away it is.
  Parsing runs on a worker thread, and a failed load always drops you back on
  the default arena with an error toast in the top-right.
- **Lightweight** — flat-shaded OpenGL 3.3, MSAA option,
  no game install required.

## Build

### Requirements

- OpenGL 3.3-capable GPU
- CMake ≥ 3.16 and a C++20 compiler (GCC 12+ / Clang 15+ / MSVC v143, VS 2022)
- SDL2 and GLEW development packages
- curl (first run only: arena collision-mesh download)

Linux (Debian / Ubuntu):

```bash
sudo apt install build-essential cmake pkg-config libsdl2-dev libglew-dev curl
```

Windows — MSYS2, in a **MINGW64** shell (closest to the Linux flow):

```bash
pacman -S mingw-w64-x86_64-toolchain mingw-w64-x86_64-cmake \
          mingw-w64-x86_64-SDL2 mingw-w64-x86_64-glew \
          mingw-w64-x86_64-pkgconf git curl
```

Windows — Visual Studio 2022 + vcpkg:

```powershell
vcpkg install sdl2:x64-windows glew:x64-windows
```

### Instructions (Linux / MSYS2)

The helper script handles submodules, asset fetching, configuration and the
build in one step:

```bash
./tools/build_linux.sh            # build into ./build
./tools/build_linux.sh --test     # build, then run the headless self-test
```

The equivalent manual steps are:

```bash
git clone --recurse-submodules <repository-url> carballer
cd carballer
./tools/fetch_assets.sh                            # arena collision meshes (public mirrors)
cmake -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j"$(nproc)"
./build/carballer
```

The same steps work in the MSYS2 MINGW64 shell — the binary is
`build/carballer.exe`; launch it from that shell so the DLLs are on `PATH`.

### Instructions (Visual Studio + vcpkg)

```powershell
git clone --recurse-submodules <repository-url> carballer
cd carballer
bash tools/fetch_assets.sh    # needs Git Bash on PATH (bash, curl, tar)
cmake -B build "-DCMAKE_TOOLCHAIN_FILE=<vcpkg-root>\scripts\buildsystems\vcpkg.cmake"
cmake --build build --config Release
build\Release\carballer.exe
```

Or let the helper script do it (it finds vcpkg via `VCPKG_ROOT` or `PATH`,
installs SDL2/GLEW if needed, and fetches the collision meshes):

```powershell
tools\build_windows.bat              # or: powershell -File tools\build_windows.ps1
tools\build_windows.bat -Run         # build, then launch the game
```

`<vcpkg-root>` is wherever vcpkg lives (e.g. `C:\vcpkg`).

Cloned without submodules? Run `git submodule update --init --recursive` first.

`settings.json` is created in the directory you launch from — run from `build/`
to keep it out of the source tree.

## Controls

| Action | Keyboard / Mouse | Gamepad |
| :-- | :-- | :-- |
| Throttle / Brake | `W` / `S` | RT / LT |
| Steer · Yaw (air) | `A` / `D` | Left stick ← → |
| Pitch (air) | `W` / `S` | Left stick ↑ ↓ |
| Air roll left / right | `Q` / `E` | LB / RB |
| Free air roll · Powerslide | `Shift` (hold) | `X` (hold) |
| Boost | Left mouse | `B` |
| Jump | Right mouse | `A` |
| Ball Cam | `Space` | `Y` |
| Camera swivel | Arrow keys / mouse | Right stick |
| Launch Ball | `B` | Back |
| Start Dribble | `V` | LS click |
| Take Possession | `T` | RS click |
| Reset Shot | `R` | D-Pad Down |
| Refill Boost | `F` | D-Pad Up |
| Menu | `Esc` | Start |
| Stats overlay | `F3` | — |

Everything — including each stick direction — is rebindable in the in-game
**Bindings** tab.

With a custom map loaded (**Settings → Map**) **Launch Ball** and **Take
Possession** change meaning: they step to the previous / next checkpoint (car
and ball teleport there) while **Reset Shot** returns to the current one —
whether you drove into it or stepped to it with those keys. **Refill Boost**
keeps its freeplay meaning everywhere except the built-in trainer modes. On
the default arena they keep the behaviour shown above. With the **Aim Trainer**
active, **Reset Shot** re-arms the current attempt on the same target, while
Launch Ball, Dribble and Take Possession are disabled. With the **Air Dribble
Challenge** active, **Reset Shot** and **Launch Ball** relaunch the ball. With
the **Car Control Trainer** active, **Reset Shot** restarts the session from
round one, and Launch Ball, Dribble and Take Possession are disabled; your car
stays suspended in place, so drive only with the air controls.

## Configuration

All options live in the settings menu (`Esc`): camera, controls, freeplay,
aim trainer, air dribble, car control, map, graphics, sound and bindings.
Values follow Rocket League's published ranges and Psyonix's defaults, and are
saved to `settings.json` on exit. The **Freeplay** tab holds the **Unlimited
Boost** toggle and the **Refill Amount** used by the Refill Boost hotkey. The
**Car Control** tab holds the round count,
ghost approach speed, minimum passing score, repeat-failed-target option, the
recommended-controls overlay toggle, standard vs reactive stick guidance, and
whether the standard DAR hint uses both directions, left only or right only.

## Acknowledgments

- [RocketSim](https://github.com/ZealanL/RocketSim) by ZealanL — the open-source
  RL physics simulation this whole project stands on.
- [Dear ImGui](https://github.com/ocornut/imgui) by Omar Cornut — the settings UI.
- [stb_image](https://github.com/nothings/stb) by Sean Barrett (public domain) —
  image loading for skyboxes and local texture maps.
- [SDL2](https://github.com/libsdl-org/SDL) — window, input and gamepad support.
- OpenGL & GLEW — rendering.
- [Rocket League](https://rocketleague.psyonix.com) by Psyonix — the game this
  trainer is modeled after; all geometry is procedural or built from publicly
  mirrored collision data, no game models are redistributed.
- Grass texture maps used for local arena rendering were sourced from
  [MalikAhed/Rocket-league-clone](https://github.com/MalikAhed/Rocket-league-clone);
  the PBR grass normal map lives in `assets/textures/grass_normal.jpg` and
  replaces the old bumpy normal texture.
- Sound effects from
  [ItsBranK/RocketLeague-Audio](https://github.com/ItsBranK/RocketLeague-Audio)
  (The Unlicense): boost, engine, jump, flip, ball impact and menu UI sounds,
  trimmed and loop-mixed into `assets/sounds/`; the flip-reset cue is an
  original two-peak synth charging sound (exact provenance in the sounds README).
- [Fennec model][fennec-thing] by Thingiverse user **PsychItsMike**
  (CC BY-NC-SA 4.0), after the original by **Adam Williams** — used for the
  drivable car body (not affiliated with or endorsed by Psyonix).
- [Liquipedia](https://liquipedia.net/rocketleague/) — camera & control setting
  ranges and defaults.
- Collision-mesh mirrors [RocketSimPy](https://github.com/pjsny/RocketSimPy),
  [rlgym-sim-rs](https://github.com/JeffA233/rlgym-sim-rs) and
  [rocket-league-gym](https://github.com/lucas-emery/rocket-league-gym) — fed to
  `tools/fetch_assets.sh`.
- Developed with [OpenCode](https://opencode.ai/), the open-source coding-agent
  CLI, using the **MiMo v2.6 Flash** model.

[fennec-thing]: https://www.thingiverse.com/thing:4195502
