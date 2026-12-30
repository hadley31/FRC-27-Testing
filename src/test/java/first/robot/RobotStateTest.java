package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.stream.IntStream;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

import first.robot.mechanism.vision.apriltag.AprilTagVision;
import first.robot.mechanism.vision.apriltag.AprilTagVisionSim;
import first.robot.util.Constants.RobotGeometryConstants;
import first.robot.util.FieldConstants;
import first.robot.util.Tuning;
import first.robot.util.TurretSnapshot;

/**
 * Covers the field-frame composition in {@link RobotState#getTurretSnapshot}: turning a chassis pose
 * and a robot-relative mounting offset into the field-relative turret state the shot solver consumes.
 *
 * <p>These are the frames that are easy to mix up — a robot-relative offset compared against a
 * field-relative target reads as a plausible number and aims nowhere near the target.
 *
 * <p>Also pins what resetting the pose does, and what "ready to shoot" means, both right now and as
 * the trigger that rides out a dip.
 */
class RobotStateTest {
  private static final double kEpsilon = 1e-9;

  /** A simulated field that renders nothing and remembers only the teleports it is told about. */
  private static final class RecordingVisionSim implements AprilTagVisionSim {
    private final List<Pose2d> m_teleports = new ArrayList<>();

    @Override
    public void update() {
    }

    @Override
    public void resetRobotPose(Pose2d robotPose) {
      m_teleports.add(robotPose);
    }
  }

  private FakeRobot m_robot;

  @BeforeAll
  static void initializeHal() {
    FakeRobot.initializeHal();
  }

  private RobotState newState() {
    m_robot = new FakeRobot();
    return m_robot.state;
  }

  /** The mounting offset rotated into the field frame for a given chassis heading. */
  private static Translation2d expectedOffset(Rotation2d robotRotation) {
    return RobotGeometryConstants.kRobotToTurret.rotateBy(robotRotation);
  }

  @Test
  void turretPositionIsFieldRelative() {
    var state = newState();
    state.resetPose(new Pose2d(3.0, 2.0, Rotation2d.ZERO));

    TurretSnapshot snapshot = state.getTurretSnapshot(Seconds.zero());
    Translation2d expected = new Translation2d(3.0, 2.0).plus(expectedOffset(Rotation2d.ZERO));

    assertEquals(expected.getX(), snapshot.position().getX(), kEpsilon);
    assertEquals(expected.getY(), snapshot.position().getY(), kEpsilon);
  }

  @Test
  void turretPositionCarriesTheMountingHeight() {
    var state = newState();

    assertEquals(
        RobotGeometryConstants.kRobotToTurret3d.getZ(),
        state.getTurretSnapshot(Seconds.zero()).position().getZ(),
        kEpsilon);
  }

  @Test
  void mountingOffsetRotatesWithTheChassis() {
    var state = newState();
    state.resetPose(new Pose2d(0.0, 0.0, Rotation2d.PI));

    TurretSnapshot snapshot = state.getTurretSnapshot(Seconds.zero());
    Translation2d expected = expectedOffset(Rotation2d.PI);

    // A 180 degree yaw must flip the offset, not leave it in the robot frame.
    assertEquals(expected.getX(), snapshot.position().getX(), kEpsilon);
    assertEquals(expected.getY(), snapshot.position().getY(), kEpsilon);
    assertEquals(
        -RobotGeometryConstants.kRobotToTurret.getX(), snapshot.position().getX(), kEpsilon);
  }

  @Test
  void snapshotCarriesTheChassisHeadingNotTheTurretHeading() {
    var state = newState();
    state.resetPose(new Pose2d(0.0, 0.0, Rotation2d.CCW_90DEG));
    m_robot.turret.getInputs().currentAngle = Degrees.of(45);

    // The turret setpoint is measured in the robot frame, so the snapshot must expose the chassis
    // heading alone. Folding the turret's own angle in here would double-count it.
    assertEquals(
        90.0,
        state.getTurretSnapshot(Seconds.zero()).robotRotation().getMeasure().in(Degrees),
        1e-9);
  }

  @Test
  void turretVelocityAddsTheLeverArmTermFromChassisRotation() {
    var state = newState();
    double omega = 1.5;
    m_robot.drive.robotRelativeSpeeds = new ChassisVelocities(0.0, 0.0, omega);

    ChassisVelocities velocity = state.getTurretSnapshot(Seconds.zero()).fieldRelativeVelocity();

    // v = omega x r. Spinning in place still sweeps the turret, which is what shoot-on-the-move has
    // to cancel; treating the chassis velocity as the turret's would miss it entirely.
    Translation2d leverArm = expectedOffset(Rotation2d.ZERO);
    assertEquals(-leverArm.getY() * omega, velocity.vx, kEpsilon);
    assertEquals(leverArm.getX() * omega, velocity.vy, kEpsilon);
  }

  @Test
  void turretVelocityIsTheChassisVelocityWhenNotRotating() {
    var state = newState();
    m_robot.drive.robotRelativeSpeeds = new ChassisVelocities(1.0, -2.0, 0.0);

    ChassisVelocities velocity = state.getTurretSnapshot(Seconds.zero()).fieldRelativeVelocity();

    assertEquals(1.0, velocity.vx, kEpsilon);
    assertEquals(-2.0, velocity.vy, kEpsilon);
  }

  @Test
  void latencyProjectsTheSnapshotForward() {
    var state = newState();
    m_robot.drive.robotRelativeSpeeds = new ChassisVelocities(2.0, 0.0, 0.0);

    double baseline = state.getTurretSnapshot(Seconds.zero()).position().getX();
    double projected = state.getTurretSnapshot(Seconds.of(0.1)).position().getX();

    // 2 m/s for 100 ms with no rotation is a straight 0.2 m of travel.
    assertEquals(baseline + 0.2, projected, 1e-9);
  }

  @Test
  void turretVelocityIsTurnedByTheProjectedHeading() {
    var state = newState();
    double omega = Math.PI / 2 / 0.5;
    m_robot.drive.robotRelativeSpeeds = new ChassisVelocities(1.0, 0.0, omega);

    TurretSnapshot snapshot = state.getTurretSnapshot(Seconds.of(0.5));

    // The robot will have turned to face +Y by then, so its forward velocity will be along +Y too.
    assertEquals(90.0, snapshot.robotRotation().getDegrees(), 1e-6);
    Translation2d leverArm = expectedOffset(Rotation2d.CCW_90DEG);
    assertEquals(-leverArm.getY() * omega, snapshot.fieldRelativeVelocity().vx, 1e-6);
    assertEquals(1.0 + leverArm.getX() * omega, snapshot.fieldRelativeVelocity().vy, 1e-6);
  }

  @Test
  void zeroLatencySnapshotMatchesTheCurrentTurretPose() {
    var state = newState();
    state.resetPose(new Pose2d(1.0, 1.0, Rotation2d.CCW_90DEG));
    m_robot.drive.robotRelativeSpeeds = new ChassisVelocities(3.0, 4.0, 1.0);

    Translation2d live = state.getTurretPose().getTranslation();
    var snapshot = state.getTurretSnapshot(Seconds.zero()).position();

    assertEquals(live.getX(), snapshot.getX(), kEpsilon);
    assertEquals(live.getY(), snapshot.getY(), kEpsilon);
  }

  @Test
  void fieldBoundsClampKeepsTheRobotFootprintInside() {
    // Guards the geometry that moved from PoseEstimator into FieldConstants.
    double maxX = (FieldConstants.FIELD_LENGTH.in(Meters)
        - RobotGeometryConstants.kRobotLengthWithBumpers.in(Meters)) / 2.0;
    double maxY = (FieldConstants.FIELD_WIDTH.in(Meters)
        - RobotGeometryConstants.kRobotWidthWithBumpers.in(Meters)) / 2.0;

    assertEquals(new Translation2d(-maxX, -maxY), clamped(-20.0, -20.0));
    assertEquals(new Translation2d(maxX, maxY), clamped(20.0, 20.0));

    // The origin is the middle of the field, so half the poses on it are negative and all of them stay.
    assertEquals(new Translation2d(-5.0, -2.0), clamped(-5.0, -2.0));
  }

  private static Translation2d clamped(double x, double y) {
    return FieldConstants.clampToFieldBounds(
        new Pose2d(x, y, Rotation2d.ZERO),
        RobotGeometryConstants.kRobotLengthWithBumpers,
        RobotGeometryConstants.kRobotWidthWithBumpers).getTranslation();
  }

  // MARK: - Alliance

  /** The tags on each hub, from the field layout the cameras solve against. */
  private static final int[] kRedHubTags = {2, 3, 4, 5, 8, 9, 10, 11};
  private static final int[] kBlueHubTags = {18, 19, 20, 21, 24, 25, 26, 27};

  @Test
  void theHubIsWhereTheFieldLayoutPutsItsTags() {
    try {
      setAlliance(AllianceStationID.BLUE_1);
      assertHubIsAmong(kBlueHubTags);

      setAlliance(AllianceStationID.RED_1);
      assertHubIsAmong(kRedHubTags);
    } finally {
      setAlliance(AllianceStationID.UNKNOWN);
    }
  }

  /** The tags sit in pairs on opposite faces of the hub, so the middle of them is the middle of it. */
  private static void assertHubIsAmong(int[] tags) {
    var x = IntStream.of(tags).mapToDouble(RobotStateTest::tagX).summaryStatistics();
    var y = IntStream.of(tags).mapToDouble(RobotStateTest::tagY).summaryStatistics();

    assertEquals((x.getMin() + x.getMax()) / 2.0, FieldConstants.getHubPosition2d().getX(), 0.01);
    assertEquals((y.getMin() + y.getMax()) / 2.0, FieldConstants.getHubPosition2d().getY(), 0.01);
  }

  private static double tagX(int id) {
    return FieldConstants.FIELD.getTagPose(id).orElseThrow().getX();
  }

  private static double tagY(int id) {
    return FieldConstants.FIELD.getTagPose(id).orElseThrow().getY();
  }

  @Test
  void theAllianceZoneIsBetweenTheHubAndItsOwnDrivers() {
    var state = newState();
    double nearBlueWall = 6.0;
    double middleOfTheField = 0.0;
    double nearRedWall = -6.0;

    try {
      setAlliance(AllianceStationID.BLUE_1);
      assertTrue(inAllianceZoneAt(state, nearBlueWall));
      assertFalse(inAllianceZoneAt(state, middleOfTheField));
      assertFalse(inAllianceZoneAt(state, nearRedWall));

      setAlliance(AllianceStationID.RED_1);
      assertFalse(inAllianceZoneAt(state, nearBlueWall));
      assertFalse(inAllianceZoneAt(state, middleOfTheField));
      assertTrue(inAllianceZoneAt(state, nearRedWall));
    } finally {
      setAlliance(AllianceStationID.UNKNOWN);
    }
  }

  private static boolean inAllianceZoneAt(RobotState state, double x) {
    state.resetPose(new Pose2d(x, 0.0, Rotation2d.ZERO));
    return state.inAllianceZone();
  }

  // MARK: - Pose

  /**
   * A pose reset reaches the simulated field, which is the one part of that plumbing this code owns.
   *
   * <p>Worth a test precisely because it is unfalsifiable from the robot's point of view: the call
   * does nothing on real hardware, where moving a pose estimate moves no robots, so it reads as
   * dead code to anyone tidying up and nothing but this notices when it goes. What it costs to lose
   * is described on {@link AprilTagVisionSim#resetRobotPose} -- the simulation keeps rendering the
   * robot part way back to where it was teleported from, on frames stamped after the reset, and the
   * filter undoes the reset on the strength of them.
   */
  @Test
  void resettingThePoseTellsTheSimulatedFieldTheRobotWasPutThere() {
    var visionSim = new RecordingVisionSim();
    var state = new FakeRobot(new AprilTagVision(List.of(), Optional.of(visionSim))).state;
    var pose = new Pose2d(5.0, 4.0, Rotation2d.CCW_90DEG);

    state.resetPose(pose);

    assertEquals(pose, state.getRobotPose());
    assertEquals(List.of(pose), visionSim.m_teleports,
        "the simulated field should have been told about the teleport, exactly once");
  }

  @Test
  void resettingTheHeadingFacesTheRobotAwayFromItsOwnDrivers() {
    var state = newState();
    state.resetPose(new Pose2d(5.0, 4.0, Rotation2d.fromDegrees(70)));

    try {
      setAlliance(AllianceStationID.RED_1);
      state.resetHeading();
      assertEquals(new Pose2d(5.0, 4.0, Rotation2d.ZERO), state.getRobotPose());

      setAlliance(AllianceStationID.BLUE_1);
      state.resetHeading();
      assertEquals(new Pose2d(5.0, 4.0, Rotation2d.PI), state.getRobotPose());
    } finally {
      setAlliance(AllianceStationID.UNKNOWN);
    }
  }

  private static void setAlliance(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  // MARK: - Shot readiness

  private static void pollTriggers() {
    Scheduler.getDefault().getDefaultEventLoop().poll();
  }

  @Test
  void sittingStillAtZeroIsNotReadyToShoot() {
    // Every mechanism is on target, but nobody has asked for a shot.
    assertFalse(newState().isPreparedToShoot());
  }

  @Test
  void movingTheAimEndsReadinessAtOnceThoughTheTriggerHoldsOn() {
    var state = newState();
    m_robot.flywheel.setTarget(RPM.of(3000));
    m_robot.moveToTargets();
    assertFalse(state.isPreparedToShoot(), "the turret and hood have not been aimed at all");

    m_robot.hood.setTarget(Degrees.of(0));
    m_robot.turret.setTarget(Degrees.of(0));
    m_robot.moveToTargets();

    pollTriggers();
    assertTrue(state.isPreparedToShoot());
    assertTrue(state.isPreparedToShootTrigger().getAsBoolean());

    m_robot.turret.setTarget(Degrees.of(90));

    pollTriggers();
    assertFalse(state.isPreparedToShoot(), "the turret has yet to move");
    // Which is why a shot may not be started on the trigger's word alone.
    assertTrue(state.isPreparedToShootTrigger().getAsBoolean(), "held through a brief dip");
  }

  @Test
  void aHaltedFlywheelIsNotReadyThoughItIsStillUpToSpeed() {
    var state = newState();
    m_robot.flywheel.setTarget(RPM.of(3000));
    m_robot.hood.setTarget(Degrees.of(0));
    m_robot.turret.setTarget(Degrees.of(0));
    m_robot.moveToTargets();
    assertTrue(state.isPreparedToShoot());

    m_robot.flywheel.halt();
    assertFalse(state.isPreparedToShoot());
  }

  // MARK: - Passing

  @Test
  void passesGoToTheRobotsOwnSideOfItsOwnEnd() {
    // The 2026 robot measured from the blue corner: 1.5 m along, and 1.3 m either side of the middle.
    double x = FieldConstants.FIELD_LENGTH.in(Meters) / 2.0 - 1.5;

    try {
      setAlliance(AllianceStationID.BLUE_1);
      assertEquals(new Translation3d(x, 1.3, 0.0), FieldConstants.getPassTarget(2.0));
      assertEquals(new Translation3d(x, -1.3, 0.0), FieldConstants.getPassTarget(-2.0));

      setAlliance(AllianceStationID.RED_1);
      assertEquals(new Translation3d(-x, 1.3, 0.0), FieldConstants.getPassTarget(2.0));
      assertEquals(new Translation3d(-x, -1.3, 0.0), FieldConstants.getPassTarget(-2.0));
    } finally {
      setAlliance(AllianceStationID.UNKNOWN);
    }
  }

  @Test
  void shotsArePassesOutsideTheAllianceZoneInTeleop() throws InterruptedException {
    var state = newState();
    try {
      setMode(RobotMode.TELEOPERATED);
      state.resetPose(new Pose2d(6.0, 2.0, Rotation2d.ZERO));
      pollTriggers();
      assertFalse(state.isPassing(), "at home");

      state.resetPose(new Pose2d(0.0, 2.0, Rotation2d.ZERO));
      pollTriggers();
      // Longer than leaving the zone has to last before it counts.
      Thread.sleep(250);
      pollTriggers();
      assertTrue(state.isPassing(), "in the middle of the field");

      Tuning.kForceHubTargeting.set(true);
      pollTriggers();
      assertFalse(state.isPassing(), "told not to");
      Tuning.kForceHubTargeting.set(false);

      setMode(RobotMode.AUTONOMOUS);
      pollTriggers();
      assertFalse(state.isPassing(), "in auto");
    } finally {
      Tuning.kForceHubTargeting.set(false);
      FakeRobot.setEnabled(false);
    }
  }

  private static void setMode(RobotMode mode) {
    DriverStationSim.setRobotMode(mode);
    FakeRobot.setEnabled(true);
  }

  @Test
  void aPassIsReadyRoughlyOnTargetAndClearOfTheHub() {
    var state = newState();
    m_robot.flywheel.setTarget(RPM.of(2300));
    m_robot.turret.setTarget(Degrees.of(0));
    m_robot.moveToTargets();
    state.resetPose(new Pose2d(0.0, 2.0, Rotation2d.ZERO));
    assertTrue(state.isPreparedToPass());

    m_robot.flywheel.getInputs().currentAngularVelocity = RPM.of(1900);
    assertTrue(state.isPreparedToPass(), "400 RPM off is close enough");
    m_robot.flywheel.getInputs().currentAngularVelocity = RPM.of(1700);
    assertFalse(state.isPreparedToPass(), "600 RPM off is not");
    m_robot.moveToTargets();

    // 2.5 ft either side of the hub.
    state.resetPose(new Pose2d(0.0, 0.7, Rotation2d.ZERO));
    assertFalse(state.isPreparedToPass(), "straight into the back of the hub");
    state.resetPose(new Pose2d(0.0, -0.8, Rotation2d.ZERO));
    assertTrue(state.isPreparedToPass());
  }

  // MARK: - Mechanisms

  /** Several of these have the same type, so nothing but this would notice two of them swapped. */
  @Test
  void eachReadingComesFromItsOwnMechanism() {
    var state = newState();
    m_robot.turret.getInputs().currentAngle = Degrees.of(1);
    m_robot.hood.getInputs().currentAngle = Degrees.of(2);
    m_robot.intakePivot.getInputs().currentAngle = Degrees.of(3);
    m_robot.flywheel.getInputs().currentAngularVelocity = RPM.of(4);
    m_robot.feeder.getInputs().currentAngularVelocity = RPM.of(5);
    m_robot.intakeRollers.getInputs().currentAngularVelocity = RPM.of(6);
    m_robot.indexer.getInputs().currentAngularVelocity = RPM.of(7);

    assertEquals(Degrees.of(1), state.getTurretAngle());
    assertEquals(Degrees.of(2), state.getHoodAngle());
    assertEquals(Degrees.of(3), state.getIntakePivotAngle());
    assertEquals(RPM.of(4), state.getFlywheelVelocity());
    assertEquals(RPM.of(5), state.getFeederVelocity());
    assertEquals(RPM.of(6), state.getIntakeRollerVelocity());
    assertEquals(RPM.of(7), state.getIndexerVelocity());
  }
}
