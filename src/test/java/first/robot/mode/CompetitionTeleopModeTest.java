package first.robot.mode;

import static first.robot.util.Constants.ElectricalConstants.MECHANISM_BUS;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RPM;

import java.util.Arrays;
import java.util.EnumSet;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;
import java.util.concurrent.locks.LockSupport;
import java.util.function.BooleanSupplier;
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

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;

import first.lib.mechanism.G3Mechanism;
import first.robot.Robot;
import first.robot.mechanism.MechanismConstants;

/**
 * Drives the whole robot program in simulation with the buttons of the driver's controller.
 *
 * <p>The modes, the buttons and the commands alongside them all belong to one command, so a mistake in
 * how they share mechanisms does not show in any one of them. It takes every button away at once.
 *
 * <p>Nothing in the robot program simulates the shooter, so {@link #moveShooterToTargets} stands in for it.
 */
class CompetitionTeleopModeTest {
  private static final int kController = 0;

  private static final Set<ControlModeValue> kTurning = EnumSet.of(
      ControlModeValue.VelocityTorqueCurrentFOC, ControlModeValue.MotionMagicVelocityTorqueCurrentFOC);

  private static final AtomicReference<Robot> s_robot = new AtomicReference<>();
  private static final AtomicReference<Throwable> s_crash = new AtomicReference<>();
  private static Thread s_robotThread;
  private static Thread s_shooterThread;
  private static long s_teleopId;

  /** The robot runs on a thread of its own, as the scheduler has to stay on the one that built it. */
  @BeforeAll
  static void startRobot() {
    HAL.initialize();
    DriverStationSim.setJoystickIsGamepad(kController, true);
    DriverStationSim.setJoystickButtonsAvailable(kController, 0x7FFF);
    DriverStationSim.setJoystickAxesAvailable(kController, 0x3F);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();

    s_robotThread = new Thread(() -> {
      try {
        var robot = new Robot();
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
    s_teleopId = Arrays.stream(DriverStationSim.getOpModeOptions())
        .filter(option -> option.name.equals("Competition Teleop"))
        .findFirst().orElseThrow().id;

    s_shooterThread = new Thread(CompetitionTeleopModeTest::moveShooterToTargets, "Shooter");
    s_shooterThread.setDaemon(true);
    s_shooterThread.start();
  }

  /** Has the shooter's motors turn as they are told to, at once, until interrupted. */
  @SuppressWarnings("resource") // They last as long as the robot program, which has this JVM to itself.
  private static void moveShooterToTargets() {
    var robot = s_robot.get();
    var flywheel = new TalonFX(MechanismConstants.kFlywheelLeaderId, MECHANISM_BUS).getSimState();
    var feederMotor = new TalonFX(MechanismConstants.kFeederLeaderId, MECHANISM_BUS);
    var feeder = feederMotor.getSimState();
    var turret = new TalonFX(MechanismConstants.kTurretId, MECHANISM_BUS).getSimState();
    var hood = new TalonFX(MechanismConstants.kHoodId, MECHANISM_BUS).getSimState();
    var hoodEncoder = new CANcoder(MechanismConstants.kHoodEncoderId, MECHANISM_BUS).getSimState();

    double feederRatio = MechanismConstants.feederConfig().Feedback.SensorToMechanismRatio;
    double turretRatio = MechanismConstants.turretConfig().Feedback.SensorToMechanismRatio;
    var hoodFeedback = MechanismConstants.hoodConfig().Feedback;

    while (!Thread.currentThread().isInterrupted()) {
      flywheel.setRotorVelocity(robot.flywheel.getTarget().orElse(RPM.zero()));
      // Asked of the motor as well, so that a feeder that only thinks it is on does not count.
      boolean feeding = kTurning.contains(feederMotor.getControlMode().refresh().getValue());
      feeder.setRotorVelocity(
          robot.feeder.getTarget().filter(target -> feeding).orElse(RPM.zero()).times(feederRatio));
      // Where the turret was when the robot was switched on is its home.
      robot.turret.getTarget().ifPresent(target -> turret.setRawRotorPosition(
          target.minus(MechanismConstants.kTurretHomeAngle).times(turretRatio)));
      robot.hood.getTarget().ifPresent(target -> {
        var hoodEncoderAngle = target.times(hoodFeedback.SensorToMechanismRatio);
        hoodEncoder.setRawPosition(hoodEncoderAngle);
        hood.setRawRotorPosition(hoodEncoderAngle.times(hoodFeedback.RotorToSensorRatio));
      });

      LockSupport.parkNanos(10_000_000);
    }
  }

  @AfterAll
  static void stopRobot() throws InterruptedException {
    setEnabled(false);
    s_shooterThread.interrupt();
    s_shooterThread.join(5000);
    s_robotThread.interrupt();
    s_robotThread.join(5000);
  }

  @BeforeEach
  void startTeleop() {
    setEnabled(false);
    sleep(100);
    // At home, with a clear shot at the hub.
    s_robot.get().state.resetPose(new Pose2d(6.0, 2.0, Rotation2d.ZERO));
    setEnabled(true);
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
    assertEquals(0, Math.abs(feederRpm()), 100);
  }

  // MARK: - Reading the robot

  private static Robot robot() {
    return s_robot.get();
  }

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

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setOpMode(s_teleopId);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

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

  private static void waitFor(String what, double seconds, BooleanSupplier condition) {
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

  private static void sleep(long milliseconds) {
    try {
      Thread.sleep(milliseconds);
    } catch (InterruptedException interrupted) {
      throw new IllegalStateException(interrupted);
    }
  }
}
