# C++ architecture

How the planner's C++ code fits together. For the configuration format, see
[configuration.md](configuration.md). For the rules the code follows, see
[coding-standards.md](coding-standards.md).

## Overview

One library, `core/`, does all the work. The benchmark links to it directly; Java and the browser reach it
through thin bindings, so every platform runs the same planner on the same configuration file.

```mermaid
flowchart LR
  json[JSON configuration] --> config
  subgraph core [core library]
    config --> model[RobotModel]
    model --> planner[Planner]
    planner --> trajectory[Trajectory]
  end
  jni[bindings/jni] --> core
  wasm[bindings/wasm] --> core
  java[Java package] --> jni
  page[Visualizer] --> wasm
```

Using the library takes three steps:

1. **Load.** `parseConfig()` turns JSON into a `RobotModel` and `PlannerOptions`. A mistake throws an
   exception that names the field, either here or when the `Planner` is created.
2. **Plan.** `Planner::plan()` takes the start state and goal, and returns a `PlanResult`. A move that cannot
   be made is a status and a message, not an exception.
3. **Follow.** `Trajectory::sample(t)` gives position, velocity and acceleration at any time.

The public headers are in `core/include/swoop/`. Those in `core/include/swoop/internal/` are shared between the
library's own source files, and may change at any time.

## The pieces

| Files | Job |
| --- | --- |
| `config` | Reads the JSON, and expands shorthand such as motor presets and collision rules |
| `model` | The robot: stages, joints, motors and shapes. Computes link positions (kinematics), the effort a motion needs (dynamics) and distances between shapes |
| `distance` | Signed distance between two shapes. Every shape is a box with rounded edges; spheres and capsules are special cases |
| `trajectory` | The motion as a cubic B-spline, and sampling it |
| `planner` | Runs a plan from request to result, using the pieces below |
| `request` | Checks a request, and works out the limits and distances its plan must keep |
| `attempts` | Optimizes and checks one seed after another, and keeps the fastest motion that passes |
| `path_search` | Searches for a path around obstacles (RRT-Connect) |
| `seeds` | Turns a straight line or a path into a first guess for the optimizer |
| `optimizer`, `banded` | Turns a guess into a fast motion. `banded` solves the linear system for each step |
| `limits` | Checks a motion against position, speed, acceleration, jerk and motor limits |
| `clearance` | Checks a motion for collisions |
| `diagnose` | Explains why a plan failed |
| `problem.hpp` | Definitions these share: the start and goal state, and tolerances |

`model` and `distance` know nothing about planning, and only `config` knows about JSON.

## What happens in `plan()`

```mermaid
flowchart TD
  request[Check the request, start and goal] --> line[Seed: straight line]
  line --> optimize[Optimize]
  optimize --> check{Within limits<br>and collision-free?}
  check -- yes --> keep[Keep it if it is the fastest so far]
  check -- no --> note[Remember why it failed]
  keep --> more{Another seed needed,<br>and time left?}
  note --> more
  more -- yes --> search[Seed: search for a path] --> optimize
  more -- no --> result[Return the fastest, or explain the failure]
```

1. **Check the request.** Positions out of range, a start or goal in collision, and joints moving too fast to
   stop are refused straight away. The speed and acceleration scales are applied here. A plan that starts at rest
   keeps to them. If the arm is already moving, a plan may exceed them where it has to, but never the full limits.
   Planning can also fail then, although it would succeed at full scale.
2. **Seed.** The first guess is a straight line between the two poses, even if it hits something, because the
   optimizer can often bend it clear.
3. **Optimize.** The optimizer adjusts the path and its duration together. It treats limits and collisions as
   penalties that grow until they are met, so its result can still be slightly outside them.
4. **Check.** `limits` and `clearance` then test the result separately. A motion over a speed, acceleration, jerk
   or motor limit is slowed down if that can fix it. One that still fails is dropped, never returned.
5. **Search if needed.** If the straight line was blocked or failed, `path_search` looks for paths around
   the obstacles, and each is optimized and checked in the same way.
6. **Finish.** The fastest motion that passed wins. If there is none, `diagnose` looks for a root cause, such as
   a motor too weak to hold the arm.

`max_time` limits all of the seeding and optimizing.

## Ideas worth knowing

**The spline keeps the problem small.** The method is k-order Markov optimization (KOMO). Each point
on the curve depends on only four control points, so each cost and constraint involves only a few neighbouring
ones. The linear system is then a narrow band, solved in time proportional to the number of segments.

**The optimizer and the checks are separate.** The optimizer mostly looks at collisions and motor limits at a
fixed set of points in time. The final checks look between them too, and do not depend on the optimizer having
got it right.

**The collision check cannot step over a thin obstacle.** `RobotModel` works out in advance how fast each pair of
shapes can close in on each other. If two shapes are 5 cm apart, `clearance` knows how long they are certain to
stay apart, and checks again no later than that.

**A `Planner` can be shared between threads.** `plan()` is `const` and keeps nothing between calls. The same
request gives the same plan unless it runs out of time.

## Bindings

- **`bindings/jni`** builds the native library in the Java jar. Java passes the configuration as JSON and gets
  back the control points; it samples them itself, so following a motion does not call into C++.
  `Trajectory.java` must therefore stay in step with `trajectory.cpp`.
- **`bindings/wasm`** compiles the core for the browser. The visualizer also uses the core's kinematics and
  contacts, so what it draws is what the planner sees.

## Where to make a change

| To add | Start in |
| --- | --- |
| A configuration field | `config.cpp`, then `ArmConfig.java` and [configuration.md](configuration.md) |
| A joint or motor limit | `limits.cpp` to check it, `optimizer.cpp` to plan within it |
| A collision shape | `Shape` in `model.hpp`, if it can be written as a rounded box |
| A better first guess | `seeds.cpp`, or `path_search.cpp` for paths around obstacles |
| A clearer failure message | `diagnose.cpp` |

`core/tests/` covers each layer: `geometry_test` (distances), `model_test` (kinematics and dynamics),
`solver_test` (the banded linear system), `trajectory_test` (sampling, and checking a finished motion),
`config_test` and `planner_test`. `core/bench/` measures planning time and success rate on random moves.
