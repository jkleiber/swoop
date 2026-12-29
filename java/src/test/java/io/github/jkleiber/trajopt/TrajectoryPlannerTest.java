package io.github.jkleiber.trajopt;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import io.github.jkleiber.trajopt.ArmConfig.Motor;
import io.github.jkleiber.trajopt.ArmConfig.Shape;
import io.github.jkleiber.trajopt.ArmConfig.Stage;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;

class TrajectoryPlannerTest {
  private static ArmConfig.Builder twoStage() {
    return ArmConfig.builder("test \"arm\" é")
        .collisionMargin(0.02)
        .plannerOption("max_time", 5)
        .obstacle(Shape.box("floor", 4, 4, 0.1).at(0, 0, -0.05, 0, 0, 0))
        .stage(
            Stage.linear("lift", 0, 0, 1)
                .origin(0, 0, 0.3)
                .limits(0, 1, 1.5, 6)
                .mass(4, 0, 0, 0)
                .motor(
                    Motor.preset("neo")
                        .count(2)
                        .gearRatio(8)
                        .drumRadius(0.025)
                        .currentLimits(60, 40)))
        .stage(
            Stage.rotational("arm", 0, 1, 0)
                .limits(-3, 3, 6, 30)
                .mass(2, 0.3, 0, 0)
                .motor(Motor.custom(2.6, 105, 1.8, 594.4, 12).gearRatio(50).currentLimits(60, 40))
                .shape(Shape.capsule("tube", 0, 0, 0, 0.6, 0, 0, 0.03)));
  }

  @Test
  void plansWithConfigBuiltInCode() {
    try (TrajectoryPlanner planner = new TrajectoryPlanner(twoStage().build())) {
      assertEquals(List.of("lift", "arm"), planner.jointNames());
      assertEquals(List.of("world/floor and arm/tube"), planner.collisionPairs());

      PlanResult result = planner.plan(PlanRequest.of(JointState.atRest(0.0, 0.0), 0.8, 2.0));
      assertTrue(result.isSuccess(), result.message());
      Trajectory t = result.trajectory().orElseThrow();
      assertArrayEquals(new double[] {0, 0}, t.sample(0).position(), 1e-9);
      assertArrayEquals(new double[] {0.8, 2.0}, t.sample(t.duration()).position(), 1e-9);

      // Velocity and acceleration are the true derivatives of position.
      double h = 1e-5;
      for (double time = 0.05; time < t.duration() - 0.05; time += 0.013) {
        JointState a = t.sample(time - h);
        JointState b = t.sample(time);
        JointState c = t.sample(time + h);
        for (int j = 0; j < 2; j++) {
          assertEquals((c.position()[j] - a.position()[j]) / (2 * h), b.velocity()[j], 1e-4);
          assertEquals((c.velocity()[j] - a.velocity()[j]) / (2 * h), b.acceleration()[j], 1e-2);
        }
      }
    }
  }

  @Test
  void replansWhileMoving() {
    try (TrajectoryPlanner planner = new TrajectoryPlanner(twoStage().build())) {
      // Plan a move, then replan to a new goal from its state at 0.2 s.
      Trajectory first =
          planner
              .plan(PlanRequest.of(JointState.atRest(0.0, 0.0), 0.8, 2.0))
              .trajectory()
              .orElseThrow();
      JointState now = first.sample(0.2);
      PlanResult next = planner.plan(PlanRequest.of(now, 0.5, -0.5));
      assertTrue(next.isSuccess(), next.message());

      JointState start = next.trajectory().orElseThrow().sample(0);
      assertArrayEquals(now.position(), start.position(), 1e-9);
      assertArrayEquals(now.velocity(), start.velocity(), 1e-9);
      assertArrayEquals(now.acceleration(), start.acceleration(), 1e-9);

      // From encoders: velocity is known, acceleration is not.
      PlanResult measured =
          planner.plan(PlanRequest.of(JointState.moving(now.position(), now.velocity()), 0.5, -0.5));
      assertTrue(measured.isSuccess(), measured.message());
      assertArrayEquals(
          now.velocity(), measured.trajectory().orElseThrow().sample(0).velocity(), 1e-9);
    }
  }

  @Test
  void changingConstraintsChangesThePlan() {
    // The same arm, with and without a slow wrist added.
    ArmConfig fast = twoStage().build();
    ArmConfig weak =
        twoStage()
            .stage(Stage.rotational("wrist", 0, 1, 0).origin(0.6, 0, 0).limits(-1, 1, 0.5, 2))
            .build();

    // The arm with the slow wrist must take longer.
    try (TrajectoryPlanner a = new TrajectoryPlanner(fast);
        TrajectoryPlanner b = new TrajectoryPlanner(weak)) {
      double quick =
          a.plan(PlanRequest.of(JointState.atRest(0.2, 0.0), 0.5, 1.0))
              .trajectory().orElseThrow().duration();
      double slow =
          b.plan(PlanRequest.of(JointState.atRest(0.2, 0.0, 0.0), 0.5, 1.0, 1.0))
              .trajectory().orElseThrow().duration();
      assertTrue(slow > 2.0 && slow > quick, slow + " vs " + quick);
    }
  }

  @Test
  void loadsTheSharedExampleFile() throws Exception {
    ArmConfig config = ArmConfig.fromFile(Path.of(System.getProperty("robots"), "elevator_arm.json"));
    try (TrajectoryPlanner planner = new TrajectoryPlanner(config)) {
      assertEquals(List.of("elevator", "shoulder", "wrist"), planner.jointNames());
      assertTrue(planner.contacts(0.3, 1.0, 0).isEmpty());
      List<TrajectoryPlanner.Contact> hits = planner.contacts(0, -1.4, 0);
      assertFalse(hits.isEmpty());
      assertTrue(hits.get(0).distance() < 0);

      PlanResult r = planner.plan(PlanRequest.of(JointState.atRest(0.3, 1.0, 0), 0, -1.4, 0));
      assertEquals(PlanResult.Status.GOAL_IN_COLLISION, r.status());
      assertTrue(r.trajectory().isEmpty());
    }
  }

  @Test
  void reportsErrorsAsExceptions() {
    // A mistake in the configuration names the field.
    var bad =
        assertThrows(
            IllegalArgumentException.class,
            () -> new TrajectoryPlanner(ArmConfig.fromJson("{\"stages\":[{\"name\":\"a\"}]}")));
    assertTrue(bad.getMessage().contains("stages[0].type"), bad.getMessage());

    TrajectoryPlanner planner = new TrajectoryPlanner(twoStage().build());
    assertThrows(IllegalArgumentException.class, () -> planner.contacts(1));
    assertEquals(
        PlanResult.Status.INVALID_REQUEST,
        planner.plan(PlanRequest.of(JointState.atRest(0.0), 1)).status());

    planner.close();
    planner.close();
    assertThrows(
        IllegalStateException.class,
        () -> planner.plan(PlanRequest.of(JointState.atRest(0.0, 0.0), 0.5, 0.5)));
  }

  @Test
  void closingWaitsForConcurrentPlans() throws Exception {
    for (int round = 0; round < 10; round++) {
      TrajectoryPlanner planner = new TrajectoryPlanner(twoStage().build());
      List<CompletableFuture<Boolean>> work = new ArrayList<>();
      for (int i = 0; i < 4; i++) {
        double goal = 0.2 + 0.2 * i;
        work.add(
            CompletableFuture.supplyAsync(
                () -> {
                  try {
                    return planner
                        .plan(PlanRequest.of(JointState.atRest(0.0, 0.0), goal, goal))
                        .isSuccess();
                  } catch (IllegalStateException closed) {
                    return true;
                  }
                }));
      }

      // Close during the plans. Each must succeed or throw IllegalStateException.
      CompletableFuture<PlanResult> async =
          planner.planAsync(PlanRequest.of(JointState.atRest(0.0, 0.0), 0.4, 0.4));
      assertTrue(async.get(10, TimeUnit.SECONDS).isSuccess());
      planner.close();
      for (CompletableFuture<Boolean> w : work) {
        assertTrue(w.get(10, TimeUnit.SECONDS));
      }
    }
  }
}
