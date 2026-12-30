package first.robot.arm;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import io.github.jkleiber.swoop.ArmConfig;
import io.github.jkleiber.swoop.JointState;
import io.github.jkleiber.swoop.PlanRequest;
import io.github.jkleiber.swoop.PlanResult;
import io.github.jkleiber.swoop.TrajectoryPlanner;
import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

class ArmMotionTest {
  private static final double PERIOD = 0.02;
  private static final double[] STOW = {0.0, 1.2, 0.0};
  private static final double[] LOW = {0.3, -0.3, 0.3};
  private static final double[] HIGH = {0.6, 0.4, -0.4};

  private TrajectoryPlanner planner;
  private ArmMotion motion;
  private double now;

  @BeforeEach
  void load() throws IOException {
    planner = new TrajectoryPlanner(ArmConfig.fromFile(Path.of("src/main/deploy/swoop/elevator_arm.json")));
    motion = new ArmMotion(planner, STOW);
  }

  @AfterEach
  void close() {
    planner.close();
  }

  /** One robot loop, in real time so that the planner gets as long as it would on a robot. */
  private JointState loop() throws InterruptedException {
    Thread.sleep((long) (PERIOD * 1000));
    now += PERIOD;
    return motion.update(now);
  }

  @Test
  void jointsAreInTheExpectedOrder() {
    assertEquals(List.of("elevator", "shoulder", "wrist"), planner.jointNames());
  }

  @Test
  void everyMoveBetweenPositionsHasAPlan() {
    double[][] positions = {STOW, LOW, HIGH};
    for (double[] from : positions) {
      for (double[] to : positions) {
        PlanResult result = planner.plan(PlanRequest.of(JointState.atRest(from), to));
        assertTrue(result.isSuccess(), result.message());
      }
    }
  }

  @Test
  void reachesTheGoal() throws InterruptedException {
    motion.moveTo(HIGH);
    JointState state = loop();
    while (!motion.isIdle()) {
      state = loop();
    }
    assertArrayEquals(HIGH, state.position(), 1e-6);
  }

  @Test
  void changesCourseWithoutAJump() throws InterruptedException {
    motion.moveTo(HIGH);
    JointState before = loop();
    while (before.velocity()[0] < 0.5) {
      before = loop();
    }
    motion.moveTo(LOW);

    // No joint may move further in one loop than its top speed allows.
    double[] topSpeed = {2.0, 6.0, 10.0};
    while (!motion.isIdle()) {
      JointState after = loop();
      for (int joint = 0; joint < 3; joint++) {
        double moved = Math.abs(after.position()[joint] - before.position()[joint]);
        assertTrue(moved <= topSpeed[joint] * PERIOD * 1.01, "joint " + joint + " jumped " + moved);
      }
      before = after;
    }
    assertArrayEquals(LOW, before.position(), 1e-6);
  }

  @Test
  void refusedGoalLeavesTheArmWhereItIs() throws InterruptedException {
    motion.moveTo(0.0, -1.5, 0.0);
    JointState state = loop();
    while (!motion.isIdle()) {
      state = loop();
    }
    assertEquals(PlanResult.Status.GOAL_IN_COLLISION, motion.lastResult().status());
    assertArrayEquals(STOW, state.position(), 0);
  }

  @Test
  void stoppingDropsTheMove() throws InterruptedException {
    motion.moveTo(HIGH);
    for (int i = 0; i < 20; i++) {
      loop();
    }
    motion.stop(LOW);
    assertTrue(motion.isIdle());
    assertArrayEquals(LOW, loop().position(), 0);
  }

  @Test
  void stagePosesFollowTheJoints() {
    // Arm straight up, wrist folded forward: the wrist joint is 0.55 m above the shoulder.
    Pose3d[] poses = ArmView.stagePoses(new double[] {0.5, Math.PI / 2, -Math.PI / 2});
    assertEquals(1.30, poses[2].getZ(), 1e-9);
    assertEquals(1.85, poses[3].getZ(), 1e-9);
    assertEquals(-0.10, poses[3].getX(), 1e-9);
    assertEquals(0, poses[3].getRotation().getAngle(), 1e-9);
  }
}
