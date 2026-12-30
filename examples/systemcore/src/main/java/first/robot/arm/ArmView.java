package first.robot.arm;

import io.github.jkleiber.swoop.JointState;
import io.github.jkleiber.swoop.PlanResult;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.telemetry.Telemetry;

/** Publishes the arm for AdvantageScope and Glass. Sizes are from elevator_arm.json, in metres. */
public final class ArmView {
  private static final double SHOULDER_X = -0.10;
  private static final double SHOULDER_Z = 0.30; // with the elevator down
  private static final double ARM_LENGTH = 0.55;
  private static final double GRIPPER_LENGTH = 0.24;
  private static final double CANVAS_CENTRE = 1.0;

  // Side view: x forward is to the right, z is up.
  private final Mechanism2d mechanism = new Mechanism2d(2, 2.5);
  private final MechanismLigament2d elevator =
      mechanism
          .getRoot("base", CANVAS_CENTRE + SHOULDER_X, 0)
          .append(new MechanismLigament2d("elevator", SHOULDER_Z, 90));
  private final MechanismLigament2d arm =
      elevator.append(new MechanismLigament2d("arm", ARM_LENGTH, 0));
  private final MechanismLigament2d gripper =
      arm.append(new MechanismLigament2d("gripper", GRIPPER_LENGTH, 0));

  /** Shows a state on the dashboards. Call once per loop. */
  public void show(JointState state) {
    double[] position = state.position();
    elevator.setLength(SHOULDER_Z + 2 * position[0]);
    arm.setAngle(Math.toDegrees(position[1]) - 90); // relative to the elevator, which points up
    gripper.setAngle(Math.toDegrees(position[2]));

    Telemetry.log("Arm/Mechanism", mechanism);
    Telemetry.log("Arm/Stages", stagePoses(position), Pose3d.struct);
    Telemetry.log("Arm/Position", position);
    Telemetry.log("Arm/Velocity", state.velocity());
    Telemetry.log("Arm/Acceleration", state.acceleration());
  }

  /** Publishes how a plan went. Call once for each new plan. */
  public void show(PlanResult result) {
    Telemetry.log("Arm/Plan/Status", result.status().toString());
    Telemetry.log("Arm/Plan/Message", result.message());
    Telemetry.log("Arm/Plan/SolveTime", result.solveTime());
    Telemetry.log("Arm/Plan/MinDistance", result.minDistance());
    Telemetry.log("Arm/Plan/ClosestPair", result.closestPair());
    result.trajectory().ifPresent(t -> Telemetry.log("Arm/Plan/Duration", t.duration()));
  }

  /**
   * Where each stage is on the robot: elevator, carriage, shoulder, wrist. The offsets and axes are the
   * "origin" and "axis" of each stage in elevator_arm.json.
   */
  static Pose3d[] stagePoses(double[] position) {
    Pose3d elevator = new Pose3d(-0.20, 0, 0.20 + position[0], Rotation3d.ZERO);
    Pose3d carriage = elevator.transformBy(slide(0, 0, 0.10 + position[0]));
    Pose3d shoulder = carriage.transformBy(turn(0.10, position[1]));
    Pose3d wrist = shoulder.transformBy(turn(0.55, position[2]));
    return new Pose3d[] {elevator, carriage, shoulder, wrist};
  }

  private static Transform3d slide(double x, double y, double z) {
    return new Transform3d(new Translation3d(x, y, z), Rotation3d.ZERO);
  }

  /** A joint {@code x} metres along its parent, turned about -y so that a positive angle is up. */
  private static Transform3d turn(double x, double angle) {
    Rotation3d rotation = new Rotation3d(VecBuilder.fill(0, -1, 0), angle);
    return new Transform3d(new Translation3d(x, 0, 0), rotation);
  }
}
