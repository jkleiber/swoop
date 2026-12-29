# Arm configuration

JSON, with `//` and `/* */` comments allowed. Units are SI: metres, radians, kilograms, volts, amps.
Unknown fields are errors, so a misspelled limit cannot be silently ignored. See
[`examples/elevator_arm.json`](../examples/elevator_arm.json) for a complete arm.

```jsonc
{
  "name": "My arm",
  "gravity": [0, 0, -9.81],
  "base": { "collision": [], "visual": [] },   // the fixed part of the robot
  "obstacles": [],                             // fixed shapes in the world, e.g. the floor
  "stages": [],
  "collision": {},
  "planner": {}
}
```

## Stages

A stage is a joint and the rigid link it moves. Each attaches to the one before it unless `parent`
names another stage or `"base"`.

| Field | Meaning |
| --- | --- |
| `name` | Unique; cannot be `base` or `world` |
| `type` | `linear` or `rotational` |
| `origin` | `{ "xyz": [x, y, z], "rpy": [roll, pitch, yaw] }` of the joint in the parent's frame, at zero |
| `axis` | Direction of travel, or rotation axis (right-hand rule) |
| `limits` | `position: [min, max]`, `velocity`, `acceleration`, optional `jerk` |
| `motor` | Optional; enables voltage and current limits |
| `follow` | Instead of `limits` and `motor`: `{ "stage", "ratio", "offset" }` moves with another stage |
| `mass`, `com`, `inertia` | Needed for useful current limits. Inertia is about the centre of mass: `[ixx, iyy, izz]`, optionally followed by `ixy, ixz, iyz` |
| `collision` | List of shapes |
| `visual` | List of CAD parts |

Use `follow` for a cascade elevator: the second stage follows the first with ratio 1, and so moves
twice as far relative to the ground.

## Motors

Either a `type`, or datasheet values `stall_torque` (N·m), `stall_current`, `free_current`,
`free_speed` (rad/s) and `nominal_voltage`.

Types: `kraken_x60`, `kraken_x60_foc`, `kraken_x44`, `kraken_x44_foc`, `falcon_500`,
`falcon_500_foc`, `neo`, `neo_550`, `neo_vortex`, `minion`.

| Field | Meaning | Default |
| --- | --- | --- |
| `count` | Motors on this joint | 1 |
| `gear_ratio` | Motor turns per output turn | 1 |
| `drum_radius` | For linear stages: turns rotation into travel | – |
| `efficiency` | Gearbox efficiency | 1 |
| `rotor_inertia` | kg·m², per motor | 0 |
| `bus_voltage` | Used to convert to supply current | 12 |
| `max_voltage` | Largest voltage to plan for; set below the bus voltage to leave room for feedback | bus voltage |
| `stator_current`, `supply_current` | Limits **per motor** | none |

## Collision

Shapes sit in the frame of the stage that owns them:

```jsonc
{ "name": "tube", "type": "capsule", "from": [0, 0, 0], "to": [0.5, 0, 0], "radius": 0.035 }
{ "name": "hand", "type": "box", "size": [0.2, 0.3, 0.1], "origin": { "xyz": [0.1, 0, 0] }, "radius": 0 }
{ "name": "tip",  "type": "sphere", "center": [0, 0, 0], "radius": 0.05 }
```

Every shape is checked against every other, unless both are on the same stage. That includes stages
joined directly by a joint, since they can fold into each other. Nothing is ignored unless you say so.

Shapes that meet at a joint overlap in every pose, so the planner reports a collision at the start.
Either end them short of the joint, or split off the piece at the joint and ignore only that, so the
rest is still checked. Ignore a whole stage pair only if it cannot collide within its joint limits.

```jsonc
"collision": {
  "margin": 0.02,                          // clearance to keep, default 0.01
  "default": "all",                        // or "none", to check only what "pairs" lists
  "ignore": [["base", "elevator"]],        // never check these
  "pairs": [{ "a": "wrist/hand", "b": "world/floor", "margin": 0.05 }]  // add, or change a margin
}
```

Name a whole stage (`"wrist"`), one shape (`"wrist/hand"`), the base (`"base"`, `"base/chassis"`) or
obstacles (`"world"`, `"world/floor"`). A name that matches nothing is an error.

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
| `frame` | `link`: modelled from this stage's joint. `base`: modelled in place on the robot, all joints at zero | `link` |
| `units` | `mm`, `cm`, `m`, `in`; STL and OBJ only, as other formats state theirs | `mm` |
| `up` | `z` or `y` | `y` for glTF, else `z` |
| `origin` | Extra `{ "xyz", "rpy" }` offset | none |

## Planner

| Field | Meaning | Default |
| --- | --- | --- |
| `max_time` | Seconds before giving up | 0.25 |
| `segments` | Spline pieces per motion; fewer is faster to plan, more is closer to time-optimal | 32 |
| `max_seeds` | Starting points tried when the direct path is blocked | 4 |
| `smoothness` | Weight on changes in acceleration | 0.001 |
| `limit_headroom` | Fraction of each limit the optimizer holds back | 0.01 |
| `max_iterations` | Newton steps per starting point | 200 |
| `random_seed` | Same seed, same plan (unless `max_time` cuts it short) | 1 |
