package io.github.jkleiber.swoop;

/**
 * Position, velocity and acceleration of every actuated joint, in the order of {@link
 * TrajectoryPlanner#jointNames()}. Units are metres or radians, and seconds.
 *
 * <p>As the start of a plan, a null velocity means at rest, and a null acceleration means unknown:
 * joints are taken to be braking just enough to stop within their range.
 */
public record JointState(double[] position, double[] velocity, double[] acceleration) {
  /** A stationary state. */
  public static JointState atRest(double... position) {
    return new JointState(position, new double[position.length], new double[position.length]);
  }

  /** A measured state whose acceleration is unknown, such as one read from encoders. */
  public static JointState moving(double[] position, double[] velocity) {
    return new JointState(position, velocity, null);
  }

  /** Unlike this record, the result shares no arrays with the caller. */
  JointState copy() {
    return new JointState(copyOrNull(position), copyOrNull(velocity), copyOrNull(acceleration));
  }

  static double[] copyOrNull(double[] array) {
    return array == null ? null : array.clone();
  }
}
