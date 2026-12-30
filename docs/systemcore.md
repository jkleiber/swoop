# Using Swoop on a Systemcore robot

A handoff for whoever adds Swoop to a WPILib 2027 Java robot project: how to add the library, run the example arm in
simulation, and then run it on a robot that **does not have the arm's motors yet**. Until they are fitted, the
trajectory is planned on the robot and shown on a dashboard, and nothing moves.

Work through it in order. Each step ends with what you should see. Stop at the first one that does not match.

## What you need

| | Version | Notes |
| --- | --- | --- |
| WPILib | 2027.1-1.0-beta or later 2027.1 | Its Java is version 25. Alpha releases use other names for some methods |
| Systemcore image | 2027.1.x | Has to match WPILib's 2027.1 |
| FIRST Driver Station | 2027.1.0-beta or later | The NI Driver Station does not work |
| Swoop jar | 0.1.0 | See the next section |

Windows, macOS and Linux all work for development.

## 1. Get the jar

The jar holds the Java classes and a native library for each platform. The robot needs `linux-arm64`, and simulation
needs the one for your computer. Use either:

- **A release**, from [Releases](https://github.com/jkleiber/swoop/releases) once there is one. It covers Linux and macOS
  on x86-64 and ARM64, and Windows on x86-64. A Windows computer with an ARM processor has to build its own.
- **Your own build**, from a clone of Swoop. Follow
  [For the FRC Systemcore](../README.md#for-the-frc-systemcore) in the README, then run `./gradlew build` in `java/`. The
  jar is `java/build/libs/swoop-java-0.1.0.jar`. It covers the robot and your kind of computer only.

**Check:** `jar tf swoop-java-0.1.0.jar` lists `native/linux-arm64/libswoop_jni.so` and a library for your computer. If
the first is missing, simulation still works but the robot program will not start.

## 2. Add it to the robot project

1. Copy the jar to `libs/` in the robot project, and commit it.
2. In the project's `build.gradle`, add one line to `dependencies`:

   ```groovy
   implementation wpi.java.vendor.java()
   implementation files('libs/swoop-java-0.1.0.jar')   // new
   ```

3. Copy `examples/elevator_arm.json` from Swoop to `src/main/deploy/swoop/elevator_arm.json`.

Nothing else is needed. WPILib already copies the jar and the `deploy` folder to the robot, and already allows native
libraries. There is no vendordep.

**Check:** `./gradlew build` succeeds.

## 3. Add the example code

[`examples/systemcore`](../examples/systemcore) has code that builds and passes its tests with WPILib 2027.1-1.0-beta. Copy
its `src` folder into a new "Timed Robot" project, replacing `Robot.java` and `Main.java`. The package is `first.robot`;
change it to match the project.

| File | What it does |
| --- | --- |
| `arm/ArmMotion.java` | Plans in the background, follows the trajectory and changes course during a move |
| `arm/ArmView.java` | Publishes the arm for dashboards |
| `Robot.java` | Loads the configuration, picks goals and calls the other two |
| `ArmMotionTest.java`, `RobotTest.java` | Unit tests, and a test of the whole program in simulation |

**Use a new project for the first test on the robot.** Enabling a robot enables everything in its program, so in an
existing project the drivetrain and other mechanisms would be live too.

To add it to an existing project later, copy the `arm` folder and move what `Robot.java` does with it into a subsystem
or mechanism. Four rules matter:

- Create one `TrajectoryPlanner` when the program starts, and keep it. Loading the configuration checks it, and an error
  names the bad field.
- Never call `plan` from the robot loop after startup. It can take 0.25 s or more; the loop has 0.02 s. `ArmMotion` uses
  `planAsync`.
- Every array holds elevator (m), shoulder (rad), wrist (rad), in that order. The carriage has no entry, as it follows the
  elevator. `planner.jointNames()` gives the order for any configuration.
- Call `ArmMotion.stop(...)` while disabled, so that enabling never resumes an old move.

**Check:** `./gradlew build` passes all 8 tests, which take about 10 s.

## 4. Test in simulation

Run "WPILib: Simulate Robot Code" with the Sim GUI, then connect AdvantageScope to the simulator. Everything is in
NetworkTables under `/Telemetry/Arm`:

| Name | What it is | Show it with |
| --- | --- | --- |
| `Mechanism` | Side view of the arm; forward is right | AdvantageScope's Mechanism tab, or Glass |
| `Stages` | 3D position of the elevator, carriage, shoulder and wrist joints | AdvantageScope's 3D Field tab |
| `Position`, `Velocity`, `Acceleration` | Target for each joint: m or rad, per s, per s² | Line graph |
| `Plan/Status`, `Plan/Message` | How the newest plan went | Table |
| `Plan/SolveTime`, `Plan/Duration` | Time to plan, and length of the move, in s | Table |
| `Plan/MinDistance`, `Plan/ClosestPair` | Smallest gap in the move, in m, and between what | Table |
| `LatePlans` | Plans dropped for arriving too late | Table |
| `LongestLoop` | Longest time between loops since the last enable, in s | Table |

The 3D view shows joint positions, not CAD. The origin is the middle of the robot at floor level.

In teleop, each face button of the gamepad is a goal. The names below are for an Xbox controller, and the Sim GUI can
use the keyboard instead.

| | Do this | Pass if |
| --- | --- | --- |
| S1 | Start the simulator | The console shows `joints [elevator, shoulder, wrist]` and `first plan SUCCESS` |
| S2 | Leave it disabled for 10 s, pressing buttons | The arm stays in the stowed pose, pointing up |
| S3 | Enable autonomous for 30 s | The arm cycles through high, low and stowed. `Plan/Status` stays `SUCCESS` |
| S4 | Look at `Position` and `Velocity` in S3 | Curves are smooth. Speeds stay within 2 m/s, 6 rad/s and 10 rad/s |
| S5 | Look at `Plan/Duration` in S3 | About 0.536 s to high, 0.384 s to low and 0.489 s to stowed |
| S6 | Teleop: press Y (high), then B (low) during the move | The arm bends towards the new goal without stopping or jumping |
| S7 | Teleop: press X, a goal inside the robot | `GOAL_IN_COLLISION`, a message naming the parts, and the arm stays still |
| S8 | Disable during a move, then enable again | The arm stops at once, and stays there after enabling |

A duration that is a few percent longer than in S5 is still a valid, collision-free plan. It means planning reached its
time limit, so `Plan/SolveTime` will be about 0.25 s.

Save the log of S3 (`logs/*.wpilog` in the project) to compare with the robot.

## 5. Test on the robot, without the arm's motors

The example creates no motor controllers, so it sends nothing to any motor. What the dashboard shows is the *target*. With
no motors or encoders, nothing is measured, and following the plan cannot be tested yet.

Before starting: use the example project, put the robot on blocks, keep people clear, and have someone ready to disable it.

| | Do this | Pass if |
| --- | --- | --- |
| R1 | Run `ssh systemcore@robot.local "uname -m; java -version"` | `aarch64`, and Java 25 |
| R2 | Deploy | "Build Successful", and the Driver Station shows robot code |
| R3 | Read the console, in the Driver Station's Logs tab or VS Code's RioLog | The same two `swoop:` lines as S1. Write down the time of the first plan |
| R4 | Connect AdvantageScope to the robot and leave it disabled for 1 minute | Stowed pose, no errors |
| R5 | Repeat S3 for 2 minutes | As in simulation, and `LatePlans` stays 0 |
| R6 | Compare `Plan/Duration` with S5 | The same to 0.001 s if `Plan/SolveTime` is well below 0.25 s |
| R7 | Look at `Plan/SolveTime` and `LongestLoop` in R5. Write both down | See below |
| R8 | Repeat S6, S7 and S8 | As in simulation |
| R9 | Restart the robot program 5 times, then run `ls -d /tmp/swoop*` over SSH | It starts every time, and `ls` finds nothing |

**R7 is the main thing to learn from this test**, as Swoop has not been timed on a Systemcore. A desktop computer plans
these moves in about 0.016 s.

- `Plan/SolveTime` below 0.15 s leaves plenty of room.
- `Plan/SolveTime` near 0.25 s means plans are being cut short. They are still safe, but slower. Lower `segments` in the
  configuration's `planner` section (32 by default; try 20), or raise `max_time` and `HANDOVER_DELAY` in `ArmMotion`
  together. Keep the delay at least 0.05 s longer.
- `LongestLoop` should be about 0.02 s. Compare it with the same program with no moves requested before blaming Swoop.

Download the log from the robot with AdvantageScope, and keep it with the one from S3.

## If something goes wrong

| What you see | Cause |
| --- | --- |
| `no swoop native library for linux-arm64` | The jar was built without the Systemcore compiler. Repeat the check in step 1 |
| `GLIBC_2.xx not found` | The library was built on a newer Linux than the robot has. Use WPILib's compiler or a release |
| `cannot read .../swoop/elevator_arm.json` | The configuration is not in `src/main/deploy/swoop/` |
| `IllegalArgumentException` at startup | The configuration has a mistake. The message names the field |
| `START_IN_COLLISION` | The arm's position is inside a collision shape, so the position or the shape is wrong |
| `LatePlans` goes up | Planning takes longer than `HANDOVER_DELAY`. See R7 |

## When the motors are fitted

Not part of this test. The example needs all of these first:

1. A configuration that describes the real arm: masses, limits, gear ratios and collision shapes. See
   [Arm configuration](configuration.md). `ArmView` has the example's sizes written into it, so change those too.
2. Encoders that give position from the same zero as the configuration, checked by moving the arm by hand.
3. Motor control that follows `target`: position and velocity feedback, with feedforward from its velocity and
   acceleration.
4. Measured positions in `ArmMotion.stop(...)` while disabled, instead of the last target.
5. Something that stops the arm if it falls behind the target, as Swoop assumes it does not. Collision margins have to
   cover the tracking error.
6. Low speed first: `PlanRequest.withScaling(0.2, 0.2)`.

## What has been checked

| | Checked with |
| --- | --- |
| Building the example and all its tests | WPILib 2027.1-1.0-beta and Java 25, on x86-64 Linux |
| The robot program moving the arm in autonomous | Simulation without a screen, through `RobotTest` |
| What a deploy would send | A dry run: the jar and WPILib's own files go to the robot |
| The ARM64 library | Swoop's Java tests on an emulated ARM64 processor, with the Systemcore's C library and Java 25 |
| The same plans on ARM64 as on x86-64 | The three moves in S5, to 0.000001 s, with enough time to plan |

**Not checked:** a real Systemcore, the dashboards' appearance, the gamepad, and planning time on the robot.
