package first.robot;

import first.robot.arm.ArmMotion;
import first.robot.arm.ArmView;
import io.github.jkleiber.swoop.ArmConfig;
import io.github.jkleiber.swoop.JointState;
import io.github.jkleiber.swoop.PlanRequest;
import io.github.jkleiber.swoop.PlanResult;
import io.github.jkleiber.swoop.TrajectoryPlanner;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Path;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

/** Plans and shows swoop trajectories. There are no motors: the arm on screen is where a real one should be. */
public class Robot extends TimedRobot {
  // Elevator (m), shoulder (rad), wrist (rad): the order of planner.jointNames().
  static final double[] STOW = {0.0, 1.2, 0.0};
  static final double[] LOW = {0.3, -0.3, 0.3};
  static final double[] HIGH = {0.6, 0.4, -0.4};
  static final double[] IN_THE_FLOOR = {0.0, -1.5, 0.0}; // to see a refused goal

  private static final double[][] AUTONOMOUS_CYCLE = {HIGH, LOW, STOW};

  private final TrajectoryPlanner planner = loadPlanner();
  private final ArmMotion motion = new ArmMotion(planner, STOW);
  private final ArmView view = new ArmView();
  private final Gamepad gamepad = new Gamepad(0);

  private JointState target = JointState.atRest(STOW);
  private PlanResult shownResult;
  private int cycleStep;
  private double lastLoop = Double.NaN;
  private double longestLoop;

  public Robot() {
    DataLogManager.start(); // keeps everything published below in a .wpilog file

    // Java compiles the planner's code on first use, so do that before the robot is enabled.
    PlanResult first = planner.plan(PlanRequest.of(JointState.atRest(STOW), HIGH));
    System.out.println("swoop: joints " + planner.jointNames());
    System.out.println("swoop: first plan " + first.status() + " in " + first.solveTime() + " s");
  }

  private static TrajectoryPlanner loadPlanner() {
    Path file = Filesystem.getDeployDirectory().toPath().resolve("swoop/elevator_arm.json");
    try {
      return new TrajectoryPlanner(ArmConfig.fromFile(file));
    } catch (IOException error) {
      throw new UncheckedIOException("cannot read " + file, error);
    }
  }

  /** Runs after the periodic method of the current mode. */
  @Override
  public void robotPeriodic() {
    double now = Timer.getMonotonicTimestamp();
    target = motion.update(now);
    // With motors: send `target` to them here.
    view.show(target);

    if (motion.lastResult() != shownResult) {
      shownResult = motion.lastResult();
      view.show(shownResult);
    }

    if (!Double.isNaN(lastLoop)) {
      longestLoop = Math.max(longestLoop, now - lastLoop);
    }
    lastLoop = now;
    Telemetry.log("Arm/LatePlans", motion.latePlans());
    Telemetry.log("Arm/LongestLoop", longestLoop);
  }

  @Override
  public void disabledPeriodic() {
    // With motors: hold the measured position instead, as the arm may have moved.
    motion.stop(target.position());
  }

  @Override
  public void autonomousStart() {
    cycleStep = 0;
    longestLoop = 0;
  }

  /** Moves between the three positions for as long as autonomous lasts. */
  @Override
  public void autonomousPeriodic() {
    if (motion.isIdle()) {
      motion.moveTo(AUTONOMOUS_CYCLE[cycleStep % AUTONOMOUS_CYCLE.length]);
      cycleStep++;
    }
  }

  @Override
  public void teleopStart() {
    longestLoop = 0;
  }

  /** Each face button is a goal. Press another during a move to change course. */
  @Override
  public void teleopPeriodic() {
    if (gamepad.getFaceDownButtonPressed()) {
      motion.moveTo(STOW);
    }
    if (gamepad.getFaceRightButtonPressed()) {
      motion.moveTo(LOW);
    }
    if (gamepad.getFaceUpButtonPressed()) {
      motion.moveTo(HIGH);
    }
    if (gamepad.getFaceLeftButtonPressed()) {
      motion.moveTo(IN_THE_FLOOR);
    }
  }

  @Override
  public void close() {
    planner.close();
    super.close();
  }
}
