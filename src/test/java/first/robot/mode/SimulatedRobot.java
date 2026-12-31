package first.robot.mode;

import static org.junit.jupiter.api.Assertions.fail;

import java.util.Arrays;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.BooleanSupplier;

import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

import first.robot.Robot;

/**
 * The whole robot program in simulation, with a driver station attached to it.
 *
 * <p>There can only be one, so all of it is static. Call {@link #start()} before all tests of a class and
 * {@link #stop()} after them.
 */
final class SimulatedRobot {
  private static final AtomicReference<Robot> s_robot = new AtomicReference<>();
  private static final AtomicReference<Throwable> s_crash = new AtomicReference<>();
  /** Something for the robot to do on its own thread, as nothing in it is safe to change from another. */
  private static final AtomicReference<Runnable> s_request = new AtomicReference<>();
  private static Thread s_robotThread;

  private SimulatedRobot() {
  }

  /** The robot runs on a thread of its own, as the scheduler has to stay on the one that built it. */
  static void start() {
    HAL.initialize();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();

    s_robotThread = new Thread(() -> {
      try {
        var robot = new Robot();
        Scheduler.getDefault().addPeriodic(() -> {
          var request = s_request.getAndSet(null);
          if (request != null) {
            request.run();
          }
        });
        s_robot.set(robot);
        robot.startCompetition();
      } catch (Throwable crash) {
        s_crash.set(crash);
      }
    }, "Robot");
    s_robotThread.setDaemon(true);
    s_robotThread.start();

    waitFor("the robot to be built", 30, () -> s_robot.get() != null);
    waitFor("the opmodes to be published", 5, () -> DriverStationSim.getOpModeOptions().length > 0);
  }

  static void stop() throws InterruptedException {
    disable();
    s_robotThread.interrupt();
    s_robotThread.join(5000);
  }

  static Robot robot() {
    return s_robot.get();
  }

  /** Does something on the robot's thread, and comes back once it is done. */
  static void onRobot(Runnable request) {
    s_request.set(request);
    waitFor("the robot to do as asked", 5, () -> s_request.get() == null);
  }

  /** Picks an opmode by the name the driver station lists it under. */
  static void select(RobotMode mode, String opMode) {
    long id = Arrays.stream(DriverStationSim.getOpModeOptions())
        .filter(option -> option.name.equals(opMode))
        .findFirst().orElseThrow().id;
    DriverStationSim.setOpMode(id);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.notifyNewData();
  }

  static void enable() {
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  static void disable() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  static void waitFor(String what, double seconds, BooleanSupplier condition) {
    long deadline = System.nanoTime() + (long) (seconds * 1e9);
    while (!condition.getAsBoolean()) {
      if (s_crash.get() != null) {
        fail("The robot program crashed", s_crash.get());
      }
      if (System.nanoTime() > deadline) {
        fail("Gave up waiting for " + what);
      }
      sleep(10);
    }
  }

  static void sleep(long milliseconds) {
    try {
      Thread.sleep(milliseconds);
    } catch (InterruptedException interrupted) {
      throw new IllegalStateException(interrupted);
    }
  }
}
