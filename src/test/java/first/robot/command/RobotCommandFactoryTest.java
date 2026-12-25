package first.robot.command;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import first.robot.FakeRobot;
import first.robot.mechanism.drive.DriveHeadingController;
import first.robot.util.Constants;
import first.robot.util.SwerveInputStream;
import first.robot.util.Tuning;

/** Pins when fuel is let into the shooter, and what the turret does while nobody is shooting. */
class RobotCommandFactoryTest {
  /** Either side of the hub, so that the turret has a long way to go between them. */
  private static final Pose2d kLeftOfHub = new Pose2d(3.0, 7.0, Rotation2d.ZERO);
  private static final Pose2d kRightOfHub = new Pose2d(3.0, 1.0, Rotation2d.ZERO);

  private final Scheduler m_scheduler = Scheduler.getDefault();
  private FakeRobot m_robot;
  private RobotCommandFactory m_commands;

  @BeforeAll
  static void initializeHal() {
    FakeRobot.initializeHal();
  }

  @BeforeEach
  void setUp() {
    FakeRobot.setEnabled(true);
    m_robot = new FakeRobot();
    m_robot.state.resetPose(kLeftOfHub);
    m_commands = new RobotCommandFactory(
        m_robot.state,
        m_robot.drive,
        m_robot.turret,
        m_robot.hood,
        m_robot.flywheel,
        m_robot.feeder,
        m_robot.intakePivot,
        m_robot.intakeRollers,
        SwerveInputStream.of(
            m_robot.state::getRobotPose,
            new DriveHeadingController(
                Constants.DriveConstants.kMaxAngularVelocity, "Test/RobotCommandFactory")));
  }

  @AfterEach
  void tearDown() {
    m_scheduler.cancelAll();
    m_scheduler.run();
    Tuning.kAutoAim.set(false);
    Tuning.kFixedTurretMode.set(false);
    FakeRobot.setEnabled(false);
  }

  private void runLoops() {
    for (int loop = 0; loop < 3; loop++) {
      m_scheduler.run();
    }
  }

  @Test
  void fuelIsHeldUntilEverythingIsOnTarget() {
    m_scheduler.schedule(m_commands.autoAimAndShoot());

    runLoops();
    assertFalse(m_robot.isFeeding(), "nothing has moved yet");

    m_robot.moveToTargets();
    runLoops();
    assertTrue(m_robot.isFeeding());
  }

  @Test
  void feedingStopsWhenTheAimIsLost() throws InterruptedException {
    m_scheduler.schedule(m_commands.autoAimAndShoot());
    runLoops();
    m_robot.moveToTargets();
    runLoops();

    m_robot.turret.getInputs().currentAngle = m_robot.turret.getTarget().plus(Degrees.of(20));
    runLoops();
    assertTrue(m_robot.isFeeding(), "a brief dip is ridden out");

    // Longer than readiness is held for.
    Thread.sleep(150);
    runLoops();
    assertFalse(m_robot.isFeeding());
  }

  @Test
  void aSecondShotDoesNotFeedOnTheFirstOnesTargets() {
    Command first = m_commands.autoAimAndShoot();
    m_scheduler.schedule(first);
    runLoops();
    m_robot.moveToTargets();
    runLoops();
    m_scheduler.cancel(first);
    m_scheduler.run();
    assertFalse(m_robot.isFeeding());

    // As in auto: nothing halts the mechanisms between shots, so they sit exactly on the old targets.
    m_robot.state.resetPose(kRightOfHub);
    m_scheduler.schedule(m_commands.autoAimAndShoot());
    runLoops();
    assertFalse(m_robot.isFeeding(), "the turret is still pointing at the last shot");

    m_robot.moveToTargets();
    runLoops();
    assertTrue(m_robot.isFeeding());
  }

  @Test
  void inFixedTurretModeFuelIsHeldUntilTheChassisFacesTheHub() {
    Tuning.kFixedTurretMode.set(true);
    m_scheduler.schedule(m_commands.autoAimAndShoot());
    runLoops();
    m_robot.moveToTargets();
    runLoops();

    assertEquals(0.0, m_robot.turret.getTarget().in(Degrees), 1e-9, "parked");
    assertFalse(m_robot.isFeeding(), "the shooter is ready, but the robot faces the wrong way");
  }

  // MARK: - The turret by default

  private double turretTargetAt(Pose2d pose) {
    m_robot.state.resetPose(pose);
    runLoops();
    return m_robot.turret.getTarget().in(Degrees);
  }

  @Test
  void theIdleTurretFollowsTheHubOnlyWhileAutoAimIsOn() {
    m_scheduler.schedule(m_commands.trackHubWithTurret());
    m_robot.turret.setTarget(Degrees.of(12));

    assertEquals(12.0, turretTargetAt(kLeftOfHub), 1e-9, "off, so it holds");
    assertEquals(12.0, turretTargetAt(kRightOfHub), 1e-9);

    Tuning.kAutoAim.set(true);
    assertNotEquals(turretTargetAt(kLeftOfHub), turretTargetAt(kRightOfHub), 10.0);
  }

  @Test
  void theIdleTurretParksInFixedTurretMode() {
    Tuning.kAutoAim.set(true);
    Tuning.kFixedTurretMode.set(true);
    m_scheduler.schedule(m_commands.trackHubWithTurret());

    assertEquals(0.0, turretTargetAt(kLeftOfHub), 1e-9);
    assertEquals(0.0, turretTargetAt(kRightOfHub), 1e-9);
  }
}
