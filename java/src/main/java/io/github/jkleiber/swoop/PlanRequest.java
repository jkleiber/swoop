package io.github.jkleiber.swoop;

/**
 * What to plan. Arrays follow {@link TrajectoryPlanner#jointNames()}.
 *
 * <p>A motion that starts at rest stays within the scaled limits, unless the goal velocity is itself
 * faster. If the arm is already moving, a plan may exceed them where it has to, but never the full
 * limits. Planning can also fail then; try again with a scale of 1.
 *
 * @param start current state; pass the state sampled from the running trajectory to replan smoothly,
 *     or {@link JointState#moving} with encoder readings
 * @param goalPosition target joint positions
 * @param goalVelocity joint velocities on arrival, or null to stop
 * @param velocityScale fraction (0, 1] of every velocity limit to use
 * @param accelerationScale fraction (0, 1] of every acceleration limit to use
 */
public record PlanRequest(
    JointState start,
    double[] goalPosition,
    double[] goalVelocity,
    double velocityScale,
    double accelerationScale) {

  public static PlanRequest of(JointState start, double... goalPosition) {
    return new PlanRequest(start, goalPosition, null, 1, 1);
  }

  public PlanRequest withGoalVelocity(double... velocity) {
    return new PlanRequest(start, goalPosition, velocity, velocityScale, accelerationScale);
  }

  public PlanRequest withScaling(double velocity, double acceleration) {
    return new PlanRequest(start, goalPosition, goalVelocity, velocity, acceleration);
  }

  /** Unlike this record, the result shares no arrays with the caller. */
  PlanRequest copy() {
    return new PlanRequest(
        start.copy(),
        JointState.copyOrNull(goalPosition),
        JointState.copyOrNull(goalVelocity),
        velocityScale,
        accelerationScale);
  }
}
