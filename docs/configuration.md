# Arm configuration

JSON, with `//` and `/* */` comments allowed. Units are SI, with angles in radians. Where a field shows
two units, the first is for `linear` stages and the second for `rotational` ones.
Unknown fields are errors, so a misspelled limit cannot be silently ignored. See
[`examples/elevator_arm.json`](../examples/elevator_arm.json) for a complete arm.

```jsonc
{
  "name": "My arm",
  "gravity": [0, 0, -9.81],                    // m/s²
  "base": { "collision": [], "visual": [] },   // the fixed part of the robot
  "obstacles": [],                             // fixed shapes in the world, e.g. the floor
  "stages": [],
  "collision": {},
  "planner": {}
}
```

## Stages

A stage is a joint and the rigid link it moves. Each attaches to the one before it unless `parent`
names an earlier stage or `"base"`. Up to 16 stages can have their own `limits`.

| Field | Meaning | Default |
| --- | --- | --- |
| `name` | Unique; cannot be `base` or `world`, or contain `/` | required |
| `type` | `linear` or `rotational` | required |
| `parent` | The stage this one attaches to | the stage before |
| `origin` | Where the joint is in the parent's frame, with the joint at zero; see below | zero |
| `axis` | Direction of travel, or rotation axis (right-hand rule), in the frame `origin` gives. No unit; any length works | required |
| `limits` | See below | required without `follow` |
| `motor` | Turns on voltage and current limits | none |
| `follow` | Instead of `limits` and `motor`: `{ "stage", "ratio", "offset" }` moves with an earlier stage | none |
| `mass` | kg. Needed for useful current limits, as are `com` and `inertia` | 0 |
| `com` | Centre of mass `[x, y, z]` in the stage's frame, m | zero |
| `inertia` | About the centre of mass, along the stage's axes, kg·m²: `[ixx, iyy, izz]`, optionally followed by `ixy, ixz, iyz` | zero |
| `collision` | List of shapes | none |
| `visual` | List of CAD parts | none |

An `origin` is `{ "xyz": [x, y, z], "rpy": [roll, pitch, yaw] }`, with `xyz` in m and `rpy` in rad. As in
URDF, `rpy` turns about the parent's x axis, then its y axis, then its z axis.

| Field in `limits` | Unit | Default |
| --- | --- | --- |
| `position` | `[min, max]`, m or rad | required |
| `velocity` | m/s or rad/s | required |
| `acceleration` | m/s² or rad/s² | required |
| `jerk` | m/s³ or rad/s³ | no limit |

| Field in `follow` | Unit | Default |
| --- | --- | --- |
| `stage` | Name of the earlier stage | required |
| `ratio` | This stage's m or rad, per m or rad of the stage it follows | 1 |
| `offset` | m or rad | 0 |

Use `follow` for a cascade elevator: the second stage follows the first with ratio 1, and so moves
twice as far relative to the ground.

## Motors

Either a `type`, or datasheet values `stall_torque` (N·m), `stall_current` (A), `free_current` (A,
default 0), `free_speed` (rad/s) and `nominal_voltage` (V, default 12).

Types: `kraken_x60`, `kraken_x60_foc`, `kraken_x44`, `kraken_x44_foc`, `falcon_500`,
`falcon_500_foc`, `neo`, `neo_550`, `neo_vortex`, `minion`.

| Field | Meaning | Unit | Default |
| --- | --- | --- | --- |
| `count` | Motors on this joint | motors, 1 to 1,000,000 | 1 |
| `gear_ratio` | Motor turns per output turn | no unit | 1 |
| `drum_radius` | Needed on linear stages: turns rotation into travel. Without it, `gear_ratio` is taken as motor radians per metre | m | none |
| `efficiency` | Gearbox efficiency | fraction, above 0, up to 1 | 1 |
| `rotor_inertia` | Per motor | kg·m² | 0 |
| `bus_voltage` | Used to convert to supply current | V | 12 |
| `max_voltage` | Largest voltage to plan for; set below the bus voltage to leave room for feedback | V | bus voltage |
| `stator_current`, `supply_current` | Limits **per motor** | A | none |

## Collision

Shapes sit in the frame of the stage that owns them. All lengths are in metres, and `rpy` is in radians.
A box's optional `radius` (default 0) pads it on every side. A shape's `name` is optional, and must be
unique within its stage:

```jsonc
{ "name": "tube", "type": "capsule", "from": [0, 0, 0], "to": [0.5, 0, 0], "radius": 0.035 }  // m
{ "name": "hand", "type": "box", "size": [0.2, 0.3, 0.1], "radius": 0,  // m
  "origin": { "xyz": [0.1, 0, 0], "rpy": [0, 0, 0] } }                  // m, rad
{ "name": "tip",  "type": "sphere", "center": [0, 0, 0], "radius": 0.05 }  // m
```

Every shape is checked against every other, unless both are on the same stage or both are fixed (the
base and obstacles). That includes stages joined directly by a joint, since they can fold into each
other. Nothing else is ignored unless you say so.

Shapes that meet at a joint overlap in every pose, so the planner reports a collision at the start.
Either end them short of the joint, or split off the piece at the joint and ignore only that, so the
rest is still checked. Ignore a whole stage pair only if it cannot collide within its joint limits.

```jsonc
"collision": {
  "margin": 0.02,                          // clearance to keep in m, default 0.01; see below
  "default": "all",                        // or "none", to check only what "pairs" lists
  "ignore": [["base", "elevator"]],        // never check these
  "pairs": [{ "a": "wrist/hand", "b": "world/floor", "margin": 0.05 }]  // add, or change a margin (m)
}
```

Name a whole stage (`"wrist"`), one shape (`"wrist/hand"`), the base (`"base"`, `"base/chassis"`) or
obstacles (`"world"`, `"world/floor"`). A name that matches nothing is an error. A pair listed in `pairs`
is checked even if `ignore` covers it.

Keep margins above 0.00015 m. Below that, shapes may overlap by up to 0.00015 m.

If the arm starts or ends closer than the margin without touching, that pair's margin is reduced to
the smaller distance for that motion, so the arm can still leave.

## CAD parts

Used only by the visualizer, which can also fill these in for you.

```jsonc
"visual": [{ "mesh": "arm.step", "part": "Upper arm", "frame": "base" }]
```

| Field | Meaning | Default |
| --- | --- | --- |
| `mesh` | File name | required |
| `part` | One part of a file with several | all |
| `frame` | `link`: modelled from this stage's joint. `base`: modelled in place on the robot, with every joint at zero | `link` |
| `units` | Unit of the file: `mm`, `cm`, `m`, `in`; STL and OBJ only, as other formats state theirs | `mm` |
| `up` | `z` or `y` | `y` for glTF, else `z` |
| `origin` | Extra `{ "xyz", "rpy" }` offset; `xyz` in m whatever `units` says, `rpy` in rad | none |

## Planner

| Field | Meaning | Unit | Default |
| --- | --- | --- | --- |
| `max_time` | Longest time to spend planning before giving up | s, above 0, up to 3600 | 0.25 |
| `segments` | Spline pieces per motion; fewer is faster to plan, more is closer to time-optimal | pieces, 8 to 512 | 32 |
| `max_seeds` | Most starting points tried: the straight line, then searched paths if it is blocked or fails. 1 turns the search off | starting points, 1 to 1,000,000 | 4 |
| `smoothness` | Weight on changes in acceleration | no unit, above 0 | 0.001 |
| `limit_headroom` | Share of each limit the optimizer holds back; 0.01 is 1% | fraction, above 0 and below 0.5 | 0.01 |
| `max_iterations` | Newton steps per starting point | steps, 1 to 1,000,000 | 200 |
| `random_seed` | Same seed, same plan (unless `max_time` cuts it short) | no unit, whole number from 0 to 1,000,000 | 1 |
