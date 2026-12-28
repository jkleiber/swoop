package io.github.jkleiber.trajopt;

/**
 * Position, velocity and acceleration of every actuated joint, in the order of {@link
 * TrajectoryPlanner#jointNames()}. Units are metres or radians, and seconds.
 */
public record JointState(double[] position, double[] velocity, double[] acceleration) {
  /** A stationary state. */
  public static JointState atRest(double... position) {
    return new JointState(position, new double[position.length], new double[position.length]);
  }
}
