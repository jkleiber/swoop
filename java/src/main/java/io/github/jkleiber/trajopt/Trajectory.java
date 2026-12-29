package io.github.jkleiber.trajopt;

/**
 * A planned motion: a uniform cubic B-spline through joint space.
 *
 * <p>Immutable and evaluated in pure Java, so it can be sampled from a fast control loop on any
 * thread, and outlives the planner that made it.
 */
public final class Trajectory {
  private final double[] points; // column-major, joints x (segments + 3)
  private final int joints;
  private final int segments;
  private final double dt;

  Trajectory(double[] points, int joints, double dt) {
    this.points = points;
    this.joints = joints;
    this.segments = points.length / joints - 3;
    this.dt = dt;
  }

  /** Total time in seconds. */
  public double duration() {
    return segments * dt;
  }

  public int jointCount() {
    return joints;
  }

  /** State at {@code time} seconds; clamped to the start and end of the motion. */
  public JointState sample(double time) {
    JointState out = JointState.atRest(new double[joints]);
    sample(time, out);
    return out;
  }

  /** As {@link #sample(double)}, writing into {@code out} to avoid allocating. */
  public void sample(double time, JointState out) {
    // Find the segment, and how far through it we are (t, 0 to 1).
    double u = dt > 0 ? Math.min(Math.max(time / dt, 0), segments) : 0;
    int i = Math.min((int) u, segments - 1);
    double t = u - i;
    double r = 1 - t;

    // B-spline weights for position and velocity.
    double h = dt > 0 ? dt : 1;
    double b0 = r * r * r / 6;
    double b1 = (3 * t * t * t - 6 * t * t + 4) / 6;
    double b2 = (-3 * t * t * t + 3 * t * t + 3 * t + 1) / 6;
    double b3 = t * t * t / 6;
    double v0 = r * r / (2 * h);
    double v1 = (1 + 2 * t - 2 * t * t) / (2 * h);
    double v2 = t * t / (2 * h);

    // Only four control points influence a segment.
    for (int j = 0; j < joints; j++) {
      double c0 = points[i * joints + j];
      double c1 = points[(i + 1) * joints + j];
      double c2 = points[(i + 2) * joints + j];
      double c3 = points[(i + 3) * joints + j];

      out.position()[j] = b0 * c0 + b1 * c1 + b2 * c2 + b3 * c3;
      out.velocity()[j] = v0 * (c1 - c0) + v1 * (c2 - c1) + v2 * (c3 - c2);
      out.acceleration()[j] = (r * (c2 - 2 * c1 + c0) + t * (c3 - 2 * c2 + c1)) / (h * h);
    }
  }
}
