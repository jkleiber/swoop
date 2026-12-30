package first.robot.arm;

import io.github.jkleiber.swoop.JointState;
import io.github.jkleiber.swoop.PlanRequest;
import io.github.jkleiber.swoop.PlanResult;
import io.github.jkleiber.swoop.Trajectory;
import io.github.jkleiber.swoop.TrajectoryPlanner;
import java.util.concurrent.CompletableFuture;

/**
 * Plans moves in the background and says where the arm should be right now.
 *
 * <p>Call everything from the robot loop. Times are in seconds, from a clock that never goes back.
 */
public final class ArmMotion {
  /**
   * A move requested while the arm is moving starts this many seconds later, from where the arm will
   * be by then. The plan has to be ready in time, so keep this above the planner's max_time, which is
   * 0.25 s unless the configuration sets it.
   */
  static final double HANDOVER_DELAY = 0.30;

  private final TrajectoryPlanner planner;

  private double[] restPosition; // where the arm waits when it has no trajectory
  private Trajectory trajectory; // null when at rest
  private double trajectoryStart;

  private double[] nextGoal; // the newest request that is not being planned yet, or null
  private double[] pendingGoal;
  private CompletableFuture<PlanResult> pending;
  private double handoverTime; // when the pending plan starts, or NaN for as soon as it is ready

  private PlanResult lastResult;
  private int latePlans;

  public ArmMotion(TrajectoryPlanner planner, double... startPosition) {
    this.planner = planner;
    this.restPosition = startPosition.clone();
  }

  /** Asks for a move. This replaces an earlier request that is not being planned yet. */
  public void moveTo(double... position) {
    if (position.length != planner.jointNames().size()) {
      throw new IllegalArgumentException("need one position for each of " + planner.jointNames());
    }
    nextGoal = position.clone();
  }

  /** Drops every plan and holds this position. Call it while the robot is disabled. */
  public void stop(double... position) {
    restPosition = position.clone();
    trajectory = null;
    nextGoal = null;
    pending = null; // the planner still finishes it, but nobody looks at the result
  }

  /** Call once per loop. Returns the position, velocity and acceleration to follow now. */
  public JointState update(double now) {
    if (trajectory != null && now - trajectoryStart >= trajectory.duration()) {
      restPosition = trajectory.sample(trajectory.duration()).position();
      trajectory = null;
    }

    if (pending != null) {
      checkPending(now);
    }
    if (pending == null && nextGoal != null) {
      startPlanning(now);
    }
    return trajectory == null
        ? JointState.atRest(restPosition.clone())
        : trajectory.sample(now - trajectoryStart);
  }

  private void startPlanning(double now) {
    JointState start = JointState.atRest(restPosition);
    handoverTime = Double.NaN;

    // A moving arm keeps following its trajectory during planning, so plan from where that leads.
    if (trajectory != null) {
      handoverTime = now + HANDOVER_DELAY;
      double sampleTime = handoverTime - trajectoryStart;
      JointState then = trajectory.sample(sampleTime);
      start = sampleTime < trajectory.duration() ? then : JointState.atRest(then.position());
    }

    pendingGoal = nextGoal;
    nextGoal = null;
    pending = planner.planAsync(PlanRequest.of(start, pendingGoal));
  }

  private void checkPending(double now) {
    boolean startsWhenReady = Double.isNaN(handoverTime);

    // Too late: the arm has passed the state this plan starts from, so plan the same move again.
    if (!startsWhenReady && now > handoverTime && !pending.isDone()) {
      latePlans++;
      pending = null;
      if (nextGoal == null) {
        nextGoal = pendingGoal;
      }
      return;
    }

    // Wait for the plan, and then for the moment it starts from.
    if (!pending.isDone() || now < handoverTime) {
      return;
    }

    lastResult = pending.join();
    pending = null;

    // After a failed plan, the arm finishes the move it was making and stops there.
    if (lastResult.isSuccess()) {
      trajectory = lastResult.trajectory().orElseThrow();
      trajectoryStart = startsWhenReady ? now : handoverTime;
    }
  }

  /** True when the arm is at rest and no move is waiting or being planned. */
  public boolean isIdle() {
    return trajectory == null && pending == null && nextGoal == null;
  }

  /** The newest finished plan, or null before the first. */
  public PlanResult lastResult() {
    return lastResult;
  }

  /** How many plans were thrown away for missing their handover. */
  public int latePlans() {
    return latePlans;
  }
}
