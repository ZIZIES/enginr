# Enginr

Design an internal combustion engine out of parts, run it, and find out what breaks.

Enginr is a desktop app written in C11 with [raylib](https://www.raylib.com) and
[Dear ImGui](https://github.com/ocornut/imgui). You snap a crank, rods, pistons and a head
together in a 3D viewport, pick a fuel, and it solves the combustion cycle for the engine you
actually built.

## What it does

- **Building:** 55 parts with editable dimensions. Parts snap together at mount points, with
  move and rotate handles, multi-select and undo.
- **Combustion:** cylinder pressure and temperature for every crank degree, including heat lost
  to the walls and knock. Spark or compression ignition.
- **Fuels:** gasoline, diesel, Jet-A, ethanol, E85, methanol, propane.
- **Weather:** temperature, altitude, humidity, sun, rain, snow and wind all feed the physics.
  They change air density, block temperature, friction and cold starting. Enough water down the
  intake will hydrolock it.
- **Analysis:** torque, power, BSFC, P-V diagram, dyno sweep, vibration, rod stress, and a check
  on whether the engine could really run. Over-rev it and a rod lets go.
- **Views:** heat and stress overlays, cutaway, exploded view.
- **Sound:** an exhaust note synthesized from the engine's real firing order.
- **Export:** OpenSCAD source, STL, and CSV of the full cycle.

## Building

You need git, CMake 3.20 or newer, and a C/C++ compiler.

On Void Linux:

```sh
sudo xbps-install -S base-devel git cmake libX11-devel libXrandr-devel \
    libXinerama-devel libXcursor-devel libXi-devel libglvnd-devel
```

On macOS:

```sh
brew install cmake pkg-config raylib
```

Then, on either:

```sh
git clone https://github.com/ZIZIES/enginr
cd enginr
tools/fetch-deps.sh        # downloads pinned dependencies into vendor/
cmake -S . -B build
cmake --build build --parallel
./build/enginr --preset inline4 --run
```

If raylib is not installed, `fetch-deps.sh` compiles 6.0 into `vendor/`. Nothing is installed
system-wide.

STL export also needs [OpenSCAD](https://openscad.org). Everything else works without it.

There are code paths for Windows, but it has not been tested there.

## Controls

Ctrl is Cmd on macOS. Press F1 in the app for the full list.

| Input | Action |
| --- | --- |
| Middle or right drag | Orbit (pan in 2D) |
| Shift + drag | Pan |
| Wheel | Zoom |
| F / Home | Frame everything / reset camera |
| Tab | Switch between 3D and 2D |
| W / E | Move / rotate tool |
| Shift + click | Add to selection |
| Ctrl+D / Del | Duplicate / delete |
| Ctrl+Z / Ctrl+Shift+Z | Undo / redo |
| Space | Run / pause |
| . | Advance one step |
| Ctrl+R | Reset the simulation, repairing a failed engine |
| Ctrl+S / Ctrl+O | Save / open project |

## Command line

These run without opening a window:

```sh
# print the assembly, combustion, performance and balance numbers
./build/enginr --preset single --rpm 3000 --report

# the same engine on E85, 2000 m up on a cold day
./build/enginr --preset single --rpm 3000 --fuel e85 --altitude 2000 --ambient-c -10 --report

# one row per crank degree, for plotting elsewhere
./build/enginr --preset inline4 --rpm 5000 --export-csv cycle.csv

# run the test suite
./build/enginr --selftest
```

Presets are `single`, `inline2_180`, `inline2_360` and `inline4`. `--help` lists every option.

## How the model works

Each cylinder is a single-zone model: the gas is one lump at one pressure and one temperature.
Enginr integrates the first law of thermodynamics one crank degree at a time over the closed
part of the cycle, using a Wiebe function for burn rate, Woschni's correlation for wall heat
loss, and the Douaud and Eyzat integral for knock.

There is no gas flow simulation. Volumetric efficiency is an input you set, so intake and
exhaust geometry do not change the power figures. Treat the numbers as realistic estimates, not
as something to machine parts from.

## Source layout

| Path | Contents |
| --- | --- |
| `src/sim/` | Physics: kinematics, combustion, thermal, balance, loads, dyno |
| `src/parts/` | Part catalogue and dimensions |
| `src/scene/` | Placement, snapping, gizmo, camera |
| `src/render/` | 3D drawing and overlays |
| `src/ui/` | Panels, theme, file dialogs |
| `src/export/` | OpenSCAD, STL, CSV and case generation |
| `src/audio/` | Exhaust note |
| `src/app/` | App state, projects, presets, undo, self-tests |

## Known issues

- In the presets, the crank, rods and pistons sit offset from the block's bores, and the fuel
  tank is placed far away from the engine. This is only visual and does not affect the simulation results.

## License

MIT. See [LICENSE](LICENSE).
