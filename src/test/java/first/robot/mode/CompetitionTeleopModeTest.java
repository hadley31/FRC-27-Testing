package first.robot.mode;

import static first.robot.mode.SimulatedRobot.disable;
import static first.robot.mode.SimulatedRobot.enable;
import static first.robot.mode.SimulatedRobot.onRobot;
import static first.robot.mode.SimulatedRobot.robot;
import static first.robot.mode.SimulatedRobot.select;
import static first.robot.mode.SimulatedRobot.sleep;
import static first.robot.mode.SimulatedRobot.waitFor;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RPM;

import java.util.function.Predicate;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.XboxController.Axis;
import org.wpilib.driverstation.XboxController.Button;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.Measure;

import first.lib.mechanism.G3Mechanism;

/**
 * Drives the whole robot program in simulation with the buttons of the driver's controller.
 *
 * <p>The modes, the buttons and the commands alongside them all belong to one command, so a mistake in
 * how they share mechanisms does not show in any one of them. It takes every button away at once.
 */
class CompetitionTeleopModeTest {
  private static final int kController = 0;

  @BeforeAll
  static void startRobot() {
    HAL.initialize();
    DriverStationSim.setJoystickIsGamepad(kController, true);
    DriverStationSim.setJoystickButtonsAvailable(kController, 0x7FFF);
    DriverStationSim.setJoystickAxesAvailable(kController, 0x3F);
    SimulatedRobot.start();
    select(RobotMode.TELEOPERATED, "Competition Teleop");
  }

  @AfterAll
  static void stopRobot() throws InterruptedException {
    SimulatedRobot.stop();
  }

  @BeforeEach
  void startTeleop() {
    disable();
    sleep(100);
    // At home, with a clear shot at the hub.
    onRobot(() -> robot().state.resetPose(new Pose2d(6.0, 2.0, Rotation2d.ZERO)));
    enable();
    // A mechanism's target outlasts the mode that set it, so the last test's could pass for this one's.
    sleep(300);
    waitFor("the intake to stow", 5, () -> isIntakeAt(40));
  }

  @Test
  void aShotTakesTwoPressesAndSurvivesTheDriverClearingAJam() {
    tap(Button.RIGHT_BUMPER);
    waitFor("everything to get on target", 10, robot().state::isPreparedToShoot);
    sleep(300);
    assertTrue(Math.abs(feederRpm()) < 100, "one press only gets ready");

    tap(Button.RIGHT_BUMPER);
    waitFor("the shot to feed", 5, () -> feederRpm() > 1500);

    set(Button.Y, true);
    waitFor("the jam to clear", 5, () -> feederRpm() < -1500);
    assertTrue(robot().state.isPreparedToShoot(), "still aimed");

    set(Button.Y, false);
    waitFor("the shot to carry on", 5, () -> feederRpm() > 1500);

    set(Button.B, true);
    sleep(300);
    set(Button.Y, true);
    waitFor("the jam to clear again", 5, () -> feederRpm() < -1500);
    set(Button.B, false);
    set(Button.Y, false);
    waitFor("the shot to carry on again", 5, () -> feederRpm() > 1500);

    tap(Button.LEFT_BUMPER);
    waitFor("the feeder to stop", 5, () -> Math.abs(feederRpm()) < 100);
    waitFor("the intake to stow", 5, () -> isIntakeAt(40));
  }

  @Test
  void aJamCanBeClearedWhileDefending() {
    set(Button.LEFT_BUMPER, true);
    sleep(100);
    set(Button.A, true);
    waitFor("the intake to tuck in", 5, () -> isIntakeAt(65));

    // Either one may be let go first without it turning into another mode.
    set(Button.LEFT_BUMPER, false);
    sleep(100);
    set(Button.A, false);
    sleep(100);
    assertTrue(isIntakeAt(65));

    set(Button.Y, true);
    waitFor("the jam to clear", 5, () -> feederRpm() < -1500);
    assertTrue(isIntakeAt(65), "still defending");
    set(Button.Y, false);
    waitFor("the feeder to stop", 5, () -> Math.abs(feederRpm()) < 100);

    pullTrigger(Axis.LEFT_TRIGGER);
    waitFor("the intake to go down", 5, () -> isIntakeAt(0));
  }

  @Test
  void anyModeLeadsStraightToAnyOther() {
    pullTrigger(Axis.LEFT_TRIGGER);
    waitFor("the intake to go down", 5, () -> isIntakeAt(0));

    tap(Button.A);
    waitFor("the close shot", 5, () -> isAimedFor(1800, 2));

    tap(Button.X);
    waitFor("the full field pass", 5, () -> isAimedFor(2600, 25));

    tap(Button.X);
    sleep(300);
    tap(Button.A);
    waitFor("the close shot, from the middle of the other one", 5, () -> isAimedFor(1800, 2));

    pullTrigger(Axis.RIGHT_TRIGGER);
    waitFor("the intake to go down for a shot on the move", 5, () -> isIntakeAt(0));
    assertTrue(isSentTo(robot().flywheel, speed -> speed.gt(RPM.of(1200))));

    tap(Button.LEFT_BUMPER);
    waitFor("the intake to stow", 5, () -> isIntakeAt(40));
    waitFor("the hood to stow", 5, () -> isSentTo(robot().hood, angle -> angle.in(Degrees) == 0));
    waitFor("the feeder to stop", 5, () -> Math.abs(feederRpm()) < 100);
  }

  // MARK: - Reading the robot

  private static <U extends Measure<?>> boolean isSentTo(
      G3Mechanism<?, ?, U> mechanism, Predicate<U> where) {
    return mechanism.getTarget().filter(where).isPresent();
  }

  private static double feederRpm() {
    return robot().feeder.getCurrentMeasurement().in(RPM);
  }

  private static boolean isIntakeAt(double degrees) {
    return isSentTo(robot().intakePivot, angle -> Math.abs(angle.in(Degrees) - degrees) < 0.01);
  }

  private static boolean isAimedFor(double flywheelRpm, double hoodDegrees) {
    return isSentTo(robot().flywheel, speed -> Math.abs(speed.in(RPM) - flywheelRpm) < 0.01)
        && isSentTo(robot().hood, angle -> Math.abs(angle.in(Degrees) - hoodDegrees) < 0.01);
  }

  // MARK: - Driving it

  private static void set(Button button, boolean down) {
    DriverStationSim.setJoystickButton(kController, button.value, down);
    DriverStationSim.notifyNewData();
  }

  private static void tap(Button button) {
    set(button, true);
    sleep(100);
    set(button, false);
    sleep(100);
  }

  private static void pullTrigger(Axis trigger) {
    DriverStationSim.setJoystickAxis(kController, trigger.value, 1.0);
    DriverStationSim.notifyNewData();
    sleep(100);
    DriverStationSim.setJoystickAxis(kController, trigger.value, 0.0);
    DriverStationSim.notifyNewData();
    sleep(100);
  }
}
