package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** Runs the whole robot program in simulation, in real time. */
class RobotTest {
  @Test
  void autonomousMovesTheArm() throws InterruptedException {
    NetworkTableInstance.getDefault().startLocal();
    HAL.initialize();
    DriverStationSim.resetData();
    Robot robot = new Robot();
    Thread thread = new Thread(robot::startCompetition);
    thread.start();
    SimHooks.waitForProgramStart();

    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    // Note how high the elevator goes in 5 s, which is time for several moves. Telemetry goes to
    // NetworkTables under "Telemetry".
    var table = NetworkTableInstance.getDefault().getTable("Telemetry");
    double highest = 0;
    for (int i = 0; i < 100; i++) {
      Thread.sleep(50);
      double[] position = table.getEntry("Arm/Position").getDoubleArray(new double[1]);
      highest = Math.max(highest, position[0]);
    }
    robot.endCompetition();
    thread.join();
    robot.close();
    assertEquals("SUCCESS", table.getEntry("Arm/Plan/Status").getString(""));
    assertTrue(highest > 0.59, "the elevator only reached " + highest + " m");
  }
}
