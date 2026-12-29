# F3A Flight Sim

A flight simulator for F3A precision aerobatics, on the desktop, with a VR mode for a headset on a PC.
Fly it with your own RC transmitter from the pilot's spot, inside the aerobatic box.

![A snap in the box](docs/img/flight.webp)

| Menu | Radio setup |
|---|---|
| ![Menu](docs/img/menu.webp) | ![Setup panel](docs/img/setup.webp) |

* **Flight model** in C++20 at 1 kHz: snaps, spins and stall turns come from the aerodynamics.
* **Four airplanes:** Epilogue, Xigris C2, Proteus Biplane and Voyager.
* **Autopilot** that flies the whole P-27 schedule, and an overlay that shows each figure flown perfectly.
* **Radio** with flight conditions, stick conditions, rates, expo, curves and mixes.
* **Wind** with gusts, turbulence and a tree-line wake.

## Download

Each [release](../../releases) has a Mac and a Windows app: unzip it and double-click. They are not signed, so
the first start needs your OK:

* **Mac:** open it once, then choose **Open Anyway** in System Settings > Privacy & Security.
* **Windows:** choose **More info**, then **Run anyway**. The Windows app has not been tried by a person yet.

## Build and run

You need CMake 3.20, a C++20 compiler, Python 3 and [Godot 4.4 or later](https://godotengine.org/download).

```bash
cmake -S . -B build-gd -DCMAKE_BUILD_TYPE=Release -DF3A_BUILD_GDEXTENSION=ON -DF3A_BUILD_TESTS=OFF
cmake --build build-gd --config Release
godot --headless --path godot --import
godot --path godot
```

The first build downloads godot-cpp. On macOS add `-DCMAKE_OSX_ARCHITECTURES="arm64;x86_64"`.
Developed and tested on macOS with Godot 4.7. Windows, Linux and the headset have not been tested yet.

## Fly

* **Transmitter:** connect it in USB joystick mode and press **C** to calibrate.
* **Keyboard:** arrows, **A** / **D** for rudder, **W** / **S** for throttle.
* **H** lists every key, **Tab** opens the setup, **P** starts the autopilot, **Esc** opens the menu.
* **Headset:** start your OpenXR runtime first (Quest Link, Steam Link, Virtual Desktop, WiVRn or ALVR).

## Test

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build --config Release
./build/f3a_tests
./build/f3a_headless snap      # or perf, level, spin, trim, motor, cgsweep
HOME=$(mktemp -d) godot --headless --path godot -s tests/test_radio.gd
```

## Layout

| Folder | What it holds |
|---|---|
| `core/` | The flight model and the autopilot, with no dependencies |
| `gdext/` | The flight model as a Godot extension |
| `godot/` | The app: field, airplanes, view, input, radio and screens |
| `tests/`, `tools/` | The flight model's tests, and a runner without graphics |

An airplane is a text file in `godot/airplanes/` with a `.glb` model beside it.
[airplane_file.cpp](core/src/airplane_file.cpp) explains the format.

Publishing a release on GitHub builds both apps and attaches them ([release.yml](.github/workflows/release.yml)).
To try the build without a release, run **Release apps** from the Actions tab.

See the [roadmap](ROADMAP.md) for what comes next.

## Notes

* The airplanes' shapes and set-ups are partly estimates. This project is not connected with their makers,
  whose names belong to them.
* The sky, ground, trees and hills are pictures made by an image model, not a real place.

## License

[MIT](LICENSE)
