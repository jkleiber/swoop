package io.github.jkleiber.swoop;

/**
 * A planned motion: a uniform cubic B-spline through joint space.
 *
 * <p>Immutable and evaluated in pure Java, so it can be sampled from a fast control loop on any
 * thread, and outlives the planner that made it.
 */
public final class Trajectory {
  private final double[] controlPoints; // column-major, joints x (segments + 3)
  private final int jointCount;
  private final int segments;
  private final double segmentTime; // seconds

  Trajectory(double[] controlPoints, int jointCount, double segmentTime) {
    this.controlPoints = controlPoints;
    this.jointCount = jointCount;
    this.segments = controlPoints.length / jointCount - 3;
    this.segmentTime = segmentTime;
  }

  /** Total time in seconds. */
  public double duration() {
    return segments * segmentTime;
  }

  public int jointCount() {
    return jointCount;
  }

  /** State at {@code time} seconds; clamped to the start and end of the motion. */
  public JointState sample(double time) {
    JointState out = JointState.atRest(new double[jointCount]);
    sample(time, out);
    return out;
  }

  /**
   * As {@link #sample(double)}, but overwrites the arrays in {@code out} instead of allocating.
   *
   * @param out needs all three arrays, each with one element per joint. {@link JointState#atRest}
   *     makes such a state; {@link JointState#moving} does not, as it has no acceleration.
   */
  public void sample(double time, JointState out) {
    // This follows Trajectory::sample in core/src/trajectory.cpp, so change both together.
    // Find the segment that holds `time`, and the fraction of it that has passed.
    double elapsed = 0;
    if (segmentTime > 0) {
      elapsed = Math.min(Math.max(time / segmentTime, 0), segments);
    }
    int segment = Math.min((int) elapsed, segments - 1);
    double fraction = elapsed - segment;
    double remaining = 1 - fraction;

    // Position: the cubic B-spline weights of the control points.
    double positionWeight0 = remaining * remaining * remaining;
    double positionWeight1 = 3 * fraction * fraction * fraction - 6 * fraction * fraction + 4;
    double positionWeight2 =
        -3 * fraction * fraction * fraction + 3 * fraction * fraction + 3 * fraction + 1;
    double positionWeight3 = fraction * fraction * fraction;

    // Velocity: a quadratic spline over the first differences. A motion that takes no time has a
    // segment time of 0, and dividing by 1 instead gives it zero velocity and acceleration.
    double divisor = segmentTime > 0 ? segmentTime : 1;
    double velocityWeight0 = remaining * remaining;
    double velocityWeight1 = 1 + 2 * fraction - 2 * fraction * fraction;
    double velocityWeight2 = fraction * fraction;

    // Only four control points influence a segment.
    int first = segment * jointCount;
    for (int joint = 0; joint < jointCount; joint++) {
      double point0 = controlPoints[first + joint];
      double point1 = controlPoints[first + jointCount + joint];
      double point2 = controlPoints[first + 2 * jointCount + joint];
      double point3 = controlPoints[first + 3 * jointCount + joint];

      out.position()[joint] =
          (positionWeight0 * point0
                  + positionWeight1 * point1
                  + positionWeight2 * point2
                  + positionWeight3 * point3)
              / 6;

      out.velocity()[joint] =
          (velocityWeight0 * (point1 - point0)
                  + velocityWeight1 * (point2 - point1)
                  + velocityWeight2 * (point3 - point2))
              / (2 * divisor);

      // Acceleration: linear between the second differences.
      out.acceleration()[joint] =
          (remaining * (point2 - 2 * point1 + point0) + fraction * (point3 - 2 * point2 + point1))
              / (divisor * divisor);
    }
  }
}
