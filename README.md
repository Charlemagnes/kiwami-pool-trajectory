# Kiwami Pool Trajectory

An in-game DirectX 11 `.asi` overlay mod for **Yakuza Kiwami (Legacy 2019 Steam release, x64)** that predicts full multi-ball shot trajectories for the pool (billiards) minigame in both the 3D behind-the-cue camera and the overhead camera.

## Features

- Full cue-ball path & kick-shot cushion bounce prediction
- Object-ball trajectory with multi-rail cushion bounces & pocket-jaw knuckle deflection
- Multi-ball combination chains (highlights the whole chain green when pocketed)
- Ghost-ball contact circle markers
- Post-impact cue-ball deflection tangent line (shows scratch warnings in red)
- Post-impact object-ball deflection line (dashed cyan continuation after striking another ball)
- Cue-ball carom shot prediction (Q -> O -> Q -> A) with ghost ball and pocket highlighting
- Pocket hit highlights (green for pocketed object ball, red for scratch)
- Four-Ball carom mode support (closed rails, no pockets, green carom hit line)
- Human-only filter by default (hides automatically during CPU turns)
- Works seamlessly in both fullscreen and borderless windowed modes
- Uses AOB signature scanning and modifies no `.par` archives (compatible with Easy Pool, Kiwami Redux, music mods, etc.)
- Statically linked against the MSVC runtime (`/MT`) — no extra VC++ redistributable DLLs required

## Compatibility

- **Yakuza Kiwami (Legacy 2019 Steam release, x64 DX11)**
- Requires an x64 ASI loader such as **Shin Ryu Mod Manager** (which ships Ultimate ASI Loader 6.6.0 `dinput8.dll`) or standalone **Ultimate ASI Loader x64**.

## Installation

1. Ensure an x64 ASI loader (`dinput8.dll`) is installed in your game's `media\` folder:
   ```text
   <SteamLibrary>\steamapps\common\Yakuza Kiwami\media\
   ```
2. Copy both files into `media\` (or `media\scripts\` / `media\plugins\`):
   - `KiwamiPoolTrajectory.asi`
   - `KiwamiPoolTrajectory.ini`
3. Launch *Yakuza Kiwami* and start a pool match (e.g., at Vincent).

## Hotkeys (while game window is focused)

| Key | Default VK Code | Action |
|---|---|---|
| `F5` | `0x74` | Toggle trajectory overlay ON / OFF |
| `F6` | `0x75` | Reload `KiwamiPoolTrajectory.ini` live without restarting |
| `F7` | `0x76` | Toggle Debug telemetry view (rails, pockets, ball IDs, aim vector) |

## Configuration (`KiwamiPoolTrajectory.ini`)

```ini
[General]
Enabled=1               ; Start with overlay enabled (0/1)
HumanOnly=1             ; Only show during human player turns (0/1)
DebugView=0             ; Start with debug telemetry view enabled (0/1)
ToggleKey=0x74          ; Virtual-key code for toggle (default F5)
ReloadKey=0x75          ; Virtual-key code for INI reload (default F6)
DebugKey=0x76           ; Virtual-key code for debug view (default F7)
MaxCueBounces=1         ; Cue kick-shot rail bounces (0..8)
MaxObjectBounces=2      ; Object-ball rail bounces (0..8)
MaxComboDepth=3         ; Max balls in a combination chain (0..8)
MaxCueDeflectBounces=2  ; Cue deflection rail bounces (0..8)
MaxCueDeflectLength=3.5 ; Max deflection line length in table units (0..10)
LineThickness=2.5       ; Stroke thickness in pixels (0.5..10.0)
ShowCuePath=1           ; Draw cue-ball path (0/1)
ShowCueDeflection=1     ; Draw post-impact cue tangent line (0/1)
ShowCueCarom=1          ; Trace struck ball's path on cue-ball carom shots (0/1)
ShowObjectDeflection=1  ; Draw dashed post-impact path for the first object ball after striking another ball (0/1)
ShowGhostBalls=1        ; Draw ghost-ball contact circles (0/1)
HighlightPockets=1      ; Highlight targeted/scratch pockets (0/1)
ShowStatusToast=1       ; Show brief corner notification on hotkeys (0/1)

[Colors] ; Hex RRGGBBAA
CuePath=FFFFFFFF
ObjectPath=00E5FFFF
PocketHit=39FF14FF
ComboPath=FFD166FF
CueDeflection=C8A2FFFF
ScratchWarning=FF3B30FF
GhostBall=FFFFFFFF
```

## Building from Source

### Prerequisites

- Windows x64
- Visual Studio Build Tools / Visual Studio with MSVC x64 C++20 compiler
- CMake 3.20+
- Git

### Build & Test

```bat
git clone --recursive https://github.com/Charlemagnes/kiwami-pool-trajectory.git
cd kiwami-pool-trajectory

call "<VS>\VC\Auxiliary\Build\vcvars64.bat"
cmake -B build -G "NMake Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

This produces `build\KiwamiPoolTrajectory.asi` and `build\trajectory_tests.exe`.

## Troubleshooting

- Check `KiwamiPoolTrajectory.log` inside `media\` (next to the `.asi` file).
- Press `F7` during a shot to inspect the yellow rail wireframe, cyan pocket circles, ball IDs, red X at the native white guide endpoint, and aim-direction comparison telemetry.

## Credits

- [MinHook](https://github.com/TsudaKageyu/minhook) by Tsuda Kageyu (BSD-2-Clause)
- [Dear ImGui](https://github.com/ocornut/imgui) by Omar Cornut (MIT)

## License

[MIT](LICENSE)
