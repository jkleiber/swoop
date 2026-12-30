# Swoop

Fast, collision-free, near-minimum-time motions for robot arms made of linear and rotational
joints. Describe the arm once in JSON, then use it from C++, Java or the browser.

| Path | What it is |
| --- | --- |
| `core/` | C++20 planner library, tests and benchmark |
| `java/` | Java 17 package with bundled native libraries (JNI) |
| `visualizer/` | Browser app running the same C++ core as WebAssembly, with CAD import |
| `bindings/` | The JNI and WebAssembly glue |
| `examples/` | Arm configurations; format in [docs/configuration.md](docs/configuration.md) |
| `docs/` | [Architecture](docs/architecture.md), [coding standards](docs/coding-standards.md) and [use on a Systemcore robot](docs/systemcore.md) |

## Core

Needs CMake 3.22+ and a C++20 compiler. Eigen, nlohmann/json and GoogleTest are downloaded.

```sh
./scripts/setup-clang-tools.sh                 # once; lets ctest check formatting and naming
cmake -S . -B build && cmake --build build --parallel
ctest --test-dir build --parallel 8            # uses the robots in core/tests/robots, not examples/
./build/swoop_bench examples/elevator_arm.json
```

`cmake --workflow --preset dev` configures, builds and tests in one step (CMake 3.25+).

### Using the library

```cpp
#include "swoop/config.hpp"

const swoop::Config config = swoop::loadConfigFile("arm.json");
const swoop::Planner planner(config.model, config.options);

// One value per joint, in the order of the stages: metres or radians.
swoop::VecX start(3), goal(3);
start << 0.0, 1.2, 0.0;
goal << 0.6, 0.4, -0.4;

const swoop::PlanResult result = planner.plan({.start_position = start, .goal_position = goal});
if (result.ok()) {
  const swoop::State state = result.trajectory.sample(0.1);  // 0.1 s into the motion
}
```

To replan while moving, pass the position, velocity and acceleration sampled from the current
trajectory as the start. If you only have encoder readings, set `start_velocity` and leave
`start_acceleration` empty: the planner then assumes each joint is braking just enough to stop within
its range.

### Editor setup

`./scripts/setup-ide.sh` prepares code completion and live checks for any editor that uses
[clangd](https://clangd.llvm.org/installation#editor-plugins). It installs the clang tools, downloads
the C++ libraries and writes `build/compile_commands.json`. It also needs either `uv` or Python 3
with `venv`. Run it again after pulling. List a new file from `core/src` in `CMakeLists.txt`
first.

- **VS Code** runs the script each time the folder opens. The first time, install the recommended
  extensions and allow automatic tasks when asked.
- **Other editors**: set the clangd path to `.tools/clang/bin/clangd`.

`bindings/jni` also needs a JDK, from `JAVA_HOME` or WPILib. `bindings/wasm` needs Emscripten, from
`./scripts/setup-emsdk.sh`.

### Checks before each commit

`./scripts/setup-hooks.sh` makes git run the quick checks before each commit. See the
[coding standards](docs/coding-standards.md#before-each-commit).

## Java

```sh
cd java
./gradlew build                 # includes the native library for this machine
./gradlew publishToMavenLocal   # io.github.jkleiber:swoop-java:0.1.1
```

[Releases](https://github.com/jkleiber/swoop/releases) have a jar for Linux, Windows and macOS, on x86-64 and ARM64
(Windows: x86-64 only). To publish one, set the version in `java/build.gradle` and `CMakeLists.txt`, then push a
matching tag such as `v0.1.1`.

To build it yourself, `JAVA_HOME` must be a JDK, version 17 or newer; the one in WPILib will do. The build also needs
CMake and a C++ compiler, as above.

```java
var planner = new TrajectoryPlanner(ArmConfig.fromFile(Path.of("arm.json")));  // once, at startup

var pending = planner.planAsync(PlanRequest.of(JointState.atRest(0.0, 1.2, 0.0), 0.6, 0.4, -0.4));
// ...in the control loop, once pending.isDone():
PlanResult result = pending.join();
result.trajectory().ifPresent(trajectory -> follow(trajectory.sample(secondsSinceStart)));
```

If the arm is already moving, start from `trajectory.sample(seconds)`, or from
`JointState.moving(position, velocity)` when all you have is encoder readings.

`ArmConfig.builder(...)` assembles a configuration in code, for changing stages, limits or collision
rules at run time. Planning takes milliseconds or more, so keep it off the control loop with
`planAsync`. Sampling is plain Java and cheap.

### For the FRC Systemcore

[Using Swoop on a Systemcore robot](docs/systemcore.md) covers adding the jar to a WPILib 2027 project and testing it.

The jar you build works on the Systemcore if the build finds a compiler for 64-bit ARM Linux. It warns if not. WPILib's
own compiler works on Windows, macOS and Linux, and the build looks for it in the WPILib 2027 folder and on the `PATH`.
It is not part of Swoop. If WPILib is not installed, get `arm64-systemcore-2027-<your computer>` from its
[releases](https://github.com/wpilibsuite/opensdk/releases) and add its `bin` folder to the `PATH`.

- **Windows** also needs [Ninja](https://ninja-build.org), which is part of Visual Studio's "C++ CMake tools".
- **Debian and Ubuntu** can use `sudo apt install g++-aarch64-linux-gnu` instead of WPILib's compiler.

A library built elsewhere works too: copy its `libswoop_jni.so` into `java/native/linux-arm64/`.

## Visualizer

Needs Node 22.18+.

```sh
./scripts/setup-emsdk.sh        # once; installs Emscripten into .tools/
cd visualizer
npm install
npm run wasm                    # after any change to the C++ code
npm run dev
```

Drop a configuration and its CAD files onto the page. STEP, STL, OBJ and glTF are supported, and
Onshape can export a Part Studio as any of them. STEP is the best choice because it keeps units and part names.
Each part is assigned to a stage in one of two ways:

- **from its joint**: the part's origin is the joint it turns or slides on.
- **in robot position**: the part was drawn in place on the whole robot, with every joint at zero.
  This suits a Part Studio that contains several parts of the arm.

Set a new goal and press "Move to goal" during a move to replan from the arm's current velocity and
acceleration. "Start velocity" sets the speed by hand.

"Joint limits" sets each joint's range, top speed and acceleration, in degrees or metres.

Click a part's name in the side panel to highlight it in the 3D view.

To add a collision shape to a part:

- "Add collision box" fits a box around the whole part.
- "Fit box to a piece" fits one around the separate solid you click, such as one tube of a frame.
- "Add blank box" gives you one to size by hand.

"Collision shapes" lists every shape in the configuration. Select one to rename, resize or move it, or
to attach it to another stage. Ignore and margin rules follow a renamed or moved shape. They are dropped
when nothing they name is left, or when both shapes end up on the same stage.

"Ignored pairs" lists the shapes that are never checked against each other, each with a button to
remove the rule.

Changes are saved as you make them, to the robot's own file in `examples/`, keeping its comments and
layout so that version control shows only what changed. To work on robots kept elsewhere, name their
folder; CAD for `arm.json` goes in `cad/arm/` beside it:

```sh
SWOOP_ROBOTS=~/robot-code/arms npm run dev -- --host   # --host: reachable from other computers
```

With `--host`, anyone who can reach the server can also change those files. If a file changes on disk
while it is open, the page asks before overwriting it. A configuration dropped onto the page has no
file on the server, so it is not saved; use "Download". CAD dropped onto the page is not saved either.

`npm run build && npm run test:setup && npm test` runs the browser test.

## How planning works

The planner optimizes the path and its duration together, starting from a straight line. If that is
blocked or fails, it searches for a way around the obstacles. Every plan is then checked separately, and
one that fails is never returned. See [Architecture](docs/architecture.md) for the details.

Limitations:

- The arm is assumed to follow the plan. Leave collision margin for tracking error.
- Plans are locally optimal, and a blocked motion can fail although a path exists.
- Joint friction and total battery current across motors are not modelled.
- Obstacles are fixed when the planner is created.

## Third-party software

Swoop is published together with the licenses of the libraries it contains:

- **Planner**: Eigen (MPL-2.0) and JSON for Modern C++ (MIT). The Java package has their licenses in
  `META-INF/licenses/swoop/`, and each native library's zip has them beside it.
- **Visualizer**: also three.js and jsonc-parser (MIT), Emscripten's runtime (MIT), and occt-import-js for STEP
  import (LGPL-2.1, loaded as a separate file). Its Licenses link shows them all.

The texts are in [`licenses/`](licenses), and those of npm packages are added when the visualizer is built. After
changing a library or its version, update them; the tests fail if a version there is out of date.

## License

[MIT](LICENSE)
