package io.github.jkleiber.trajopt;

/**
 * What to plan. Arrays follow {@link TrajectoryPlanner#jointNames()}.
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
}
