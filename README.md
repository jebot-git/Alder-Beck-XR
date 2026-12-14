# Alder Beck

An OpenXR VR hunting simulator built on [XR64 (`xr-engine`)](https://github.com/jebot-git/xr-engine) in C++20 and OpenGL 3.3 / OpenGL ES 3.0. Launching the executable starts directly inside the 3D Hunting Lodge in the headset with zero desktop HUD or flat-screen mirroring.

## Features

### 3D Hunting Lodge & Customization
- **Single-Weapon Deployment, Ammo Bench & Hunting Lure**: Choose one firearm per outing, customize your ammunition mix across 3 balanced loads up to a full weapon + 3 full reloads (`21` / `25` / `29` rounds) with live 3D ammo piles below the wall rack, and pick either a **Deer Call** or **Boar Call** wooden hunting lure for your right hip.
- **Blind-Selection Map Table, Hunter Rank & Dynamic Contracts**: Track persistent **6-tier Hunter Rank progression** (`Novice` → `Tracker` → `Stalker` → `Woodsman` → `Marksman` → `Master`), pick any of 3 reserve Hunting Blinds on the topographic map table, and accept regular species-ideal contracts, higher-reward adverse-weather contracts, Master-rank apex trophy contracts, or **Free Roam** with randomized clock (`HH:MM`) and weather forecasts.
- **Full Hunting Jacket, Wardrobe & Live Wall Mirror**: Customize your **full hunting jacket** (tailored torso + ribbed corduroy collar, bellows pockets, brass snaps, and dynamic sleeves) across a 16-colour cloth palette alongside 14 low-poly MD3 glasses & hats (starter items plus unlocks from 7 persistent achievements), previewed live in a `512×512` offscreen FBO cabin mirror.

### 100% Physical VR Firearms & Balanced Ammunition
All three firearms are remodeled CC0 MD3s with articulated moving parts, bore-aligned zeroed iron sights, dual-hand haptics, shoulder-anchored virtual stock, spring-mass recoil, and real-sample-based mechanical foley — operated purely through physical VR interactions with zero weapon buttons:
- **Lever-Action Hunting Rifle (`.30-30 Win`, 5+1 tube, 75 m zero)**: `150gr FN`, `170gr SP`, `115gr Subsonic` · side loading gate, open-breech direct load, external hammer & half-cock safety, and physical trigger-hand-release lever cycling.
- **Bolt-Action Rifle (`.303 British`, 6+1 box mag, 100 m zero)**: `180gr SP`, `150gr Spitzer`, `174gr FMJ` · 4-stage manual bolt (lift, pull, push, lock) with raceway interlocks, rear safety flag, open-receiver top loading, and detachable box magazine.
- **Pump-Action Shotgun (`12ga`, 7+1 tube, 35 m zero)**: `00 Buck` (9 pellets), `#4 Bird` (18 pellets), `1oz Slug` · reciprocating walnut pump forend, authentic slide lock with physical action-release tab, underside lifter port, and open-port combat load.
- **Physical Hip Belt & Behind-Shoulder Stash**: Reach to the 3-pocket waist belt for unified 3D floating ammo tooltips (`PEN | VEL | TRAIT`, target game, and per-pocket spare count). Engage the safety and release both grips to sling the firearm behind your dominant shoulder, freeing both hands; reach back and squeeze to recover it.

### Ballistics, Anatomy & Living Reserve Ecology
- **Pose-Tracked Animal Anatomy**: Wild reserve species (`Stag`, `Doe`, `Boar`, `Rabbit`, `Red Fox`, plus rare Master-rank apex predator encounters) with vertex-anchored organ volumes (`Brain`, `Spine`, `Heart`, `Lungs`, `Liver`, `Gut`, `Bone`, `Flesh`, plus non-damaging stag `Antler`), through-body penetration, multi-wound staining, and ethical caliber scoring.
- **2.25 km² Living Reserve**: Lush wildflower meadows, riparian creek banks, four ponds, hunting blinds, rock/slope navigation with downhill slide, and shallow-water creek fording (with wading fire-lock) for Stag, Doe, Boar, Red Fox, and big game (Rabbit dry-only). Wildlife exhibit realistic sight/hearing/downwind-scent ranges, predator-prey dynamics, 4 basic needs (`hunger`, `thirst`, `shelter`, `mate`), slow reserve migration, permanent post-startle relocation, spatial vocalizations, and reserve-wide tracks (`Footprint`, `Droppings`, `BrokenTwig`, `Bed`, and 4-tier `Blood`) with floating 3D track freshness inspection.

### Fieldcraft Tools & Accessibility
- **Over-Shoulder Cartographic Map & Edge Compass**: Real contour/water topo map with hand-drawn red Sharpie game zones, START marker, and a side-clipped live 3D brass North compass (returns automatically on release).
- **Right-Hip Hunting Lure (Deer / Boar Call)**: Requires both hands free (firearm stashed). Grab your Lodge-selected wooden lure from your right hip, raise it to your mouth, and squeeze trigger to call nearby game — cup your offhand around the lure for deeper, longer-range projection (returns to hip automatically on release).
- **Chest-Mounted 6× Stereo Binoculars**: Grab from upper chest for tremor-stabilized stereo-correct `6×` magnification with analog `100m`/`200m`/`300m` stadiametric reticle and extended `700 m` rendering range.
- **Offhand Analog Wristwatch & Wet-Finger Wind Check**: Glance at your offhand wrist for reserve time, or touch your extended index finger to your face and raise it for a one-gesture live wind-stream reading.
- **VR Comfort & Persistence**: Standing/Crouching/Prone physical stealth, Smooth Turn (default) or 30° Snap Turn, full **Left-Handed Mode**, and self-lit 3D VR Menu with Player Statistics and atomic JSON Save/Load.

## Clone, Build & Launch

Clone recursively so the pinned XR64 engine submodule (`https://github.com/jebot-git/xr-engine.git`, revision `40e96de`) is checked out into `engine/`:

```sh
git clone --recursive https://github.com/jebot-git/Alder-Beck-XR.git
cd Alder-Beck-XR
```

### Linux OpenXR (`x86_64`)

Requires CMake 3.20+, a C++20 compiler, pkg-config, GNU `patch`, OpenGL 3.3, EGL, GLX, X11, SDL2, libopus, `nlohmann-json`, and OpenXR development headers.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 6 --target vhunt
ctest --test-dir build --output-on-failure
./build/vhunt
```

To create a portable Linux tarball (`dist/alder-beck-linux-x86_64.tar.gz`):

```sh
python3 packaging/linux/package.py
```

Override engine location with `-DXR64_SOURCE_DIR=/path/to/xr-engine` if needed.

### Windows OpenXR (`x86_64`)

Cross-compile and package a standalone portable Windows release (`dist/alder-beck-windows-x86_64.zip` with `vhunt.exe`, runtime DLLs, and `assets/`) via `packaging/windows`:

```sh
python3 packaging/windows/package.py
```

### Meta Quest (`arm64-v8a` APK)

Build, align, and sign a standalone Meta Quest OpenXR APK (`dist/alder-beck-quest-arm64.apk`) via Android NDK + JDK 17 + `packaging/quest`:

```sh
python3 packaging/quest/build_quest.py
adb install -r dist/alder-beck-quest-arm64.apk
```

## VR Controls

Controls mirror cleanly when **Left-Handed Mode** (`HAND: LEFT`) is toggled in the VR Menu (Left Stick always moves, Right Stick always turns):

| Input | Action |
| --- | --- |
| Left stick / Right stick | Head-relative locomotion / Smooth Turn (or 30° Snap Turn in VR Menu) |
| Lower headset | Physical Crouch & Prone stealth |
| Left Menu button | Open / close 3D VR Menu (Stats, Save/Load, Turn Mode, Handedness, Return to Lodge, Quit) |
| Right stick click | Toggle shoulder-anchored Virtual Stock |
| Dominant `A` (or `X` when left-handed) | Inspect nearby track freshness or recover fallen game |
| Dominant trigger | Fire (when weapon gripped & dry) / UI laser click in Lodge & VR Menu |
| Offhand grip near forend / bolt / lever / mag / safety / tab | Physically stabilize, cycle action, detach mag, flip safety, or unlock shotgun slide |
| Offhand grip at 3-pocket hip belt | Hover for 3D ammo tooltip; squeeze to draw that pocket's cartridge/shell |
| Two-handed forend + release dominant grip + clear & hold trigger | Physical dominant-hand lever or 4-stage bolt cycling |
| Engage safety + release both grips (`0.22 s`) | Stash weapon behind dominant shoulder; reach back & squeeze to recover |
| Dominant grip at right hip (both hands free) + trigger at mouth | Draw & blow Lodge-selected Hunting Lure (cup offhand around call to boost reach) |
| Offhand grip behind off-shoulder / upper chest | Pull out Cartographic Map + Compass / 6× Stereo Binoculars (auto-return on release) |
| Extended offhand index to face, then raise upward | One-gesture live wind-stream check |

## Validation

- `./build/vhunt --test`: Runs headless unit & regression suites covering terrain/habitat, equipment/ballistics/ethics, physical firearms & stashing, wardrobe & achievements, Lodge logic, FieldMap & compass, binoculars & wristwatch, headset/virtual-stock, VR menu, offline spatial audio mixing, wildlife anatomy, ecology, quests, and Save/Load.
- `./build/vhunt --check-runtime`: Runs offscreen OpenGL 3.3 Core verification (`GL_NO_ERROR`, stereo diff, `6384`/`3192` skinned arm vertices, Lodge interior & mirror FBO, Reserve stereo, 6× binoculars, and fade overlay).
- `./build/vhunt --probe-xr`: Requests 120 host OpenXR frames (`0` = stereo rendered, `2` = no renderable stereo pair, `1` = error).

## Source Map

| Path | Responsibility |
| --- | --- |
| `src/main.cpp`, `src/views.hpp`, `src/paths.hpp` | Game loop (`Lodge`/`Reserve`), fixed-step sim, stereo/6× rendering, portable asset/data paths |
| `src/firearms.{hpp,cpp}`, `src/equipment.{hpp,cpp}` | Physical VR firearm state machines, 9 balanced loads, hip belt, stashing, iron-sight zeroing |
| `src/weapon_art.{hpp,cpp}`, `src/effects.{hpp,cpp}` | Remodeled MD3 moving sub-parts, 3D ammo/belt/tooltips, ballistic casings, muzzle/impact VFX |
| `src/lodge.{hpp,cpp}`, `src/wardrobe.{hpp,cpp}` | 3D Hunting Lodge, loadout/lure/blind/quest/wardrobe boards, 6-tier Hunter Rank, 16-colour jacket, FBO mirror |
| `src/field_map.{hpp,cpp}`, `src/binoculars.{hpp,cpp}`, `src/hunting_lure.{hpp,cpp}` | Topographic map + edge compass, wind check, 6× binoculars, wristwatch, track popup, hip hunting lure |
| `src/headset.{hpp,cpp}`, `src/gloves.{hpp,cpp}`, `src/vr_menu.{hpp,cpp}` | OpenXR fusion, shoulder virtual stock, left-handed mode, full hunting jacket + DQS sleeves, 3D VR menu |
| `src/simulation.{hpp,cpp}`, `src/anatomy.{hpp,cpp}`, `src/art.{hpp,cpp}` | Wildlife ecology/predators/migration, ideal & adverse quests, pose-tracked organ penetration, tracks & wounds |
| `src/weather.{hpp,cpp}`, `src/atmosphere.{hpp,cpp}`, `src/sound.{hpp,cpp}` | Session weather presets & fronts, overcast/daylight shading, real-sample mechanical foley & spatial reserve audio |
| `src/save_game.{hpp,cpp}`, `habitat/habitat.{hpp,cpp}` | Atomic JSON Save/Load, 2.25 km² reserve terrain, meadows, wildflowers, creeks, ponds, blinds |
| `packaging/{linux,windows,quest}` | Cross-platform release packaging scripts and CMake configs |

## Credits

Prepared assets and licenses are documented in [Player arms](assets/hands/CREDITS.md) · [Cosmetics](assets/cosmetics/CREDITS.md) · [Wildlife](assets/animals/CREDITS.md) · [Equipment](assets/gear/CREDITS.md) · [Audio sources](assets/audio/CREDITS.md).
