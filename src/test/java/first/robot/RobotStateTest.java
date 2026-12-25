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
import java.util.Set;
import java.util.stream.Stream;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Time;

import first.robot.mechanism.vision.apriltag.AprilTagPoseObservation;
import first.robot.mechanism.vision.apriltag.AprilTagVision;
import first.robot.mechanism.vision.apriltag.AprilTagVisionSim;
import first.robot.util.Constants.RobotGeometryConstants;
import first.robot.util.Constants.VisionConstants;
import first.robot.util.FieldConstants;
import first.robot.util.PoseEstimator.OdometryObservation;
import first.robot.util.TurretSnapshot;

/**
 * Covers the field-frame composition in {@link RobotState#getTurretSnapshot}: turning a chassis pose
 * and a robot-relative mounting offset into the field-relative turret state the shot solver consumes.
 *
 * <p>These are the frames that are easy to mix up — a robot-relative offset compared against a
 * field-relative target reads as a plausible number and aims nowhere near the target.
 *
 * <p>Also pins that the wheels and the cameras both reach the pose, what resetting it does, and what
 * "ready to shoot" means, both right now and as the trigger that rides out a dip.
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

  /** Cameras that see whatever the test says they do. */
  private static final class FakeVision extends AprilTagVision {
    private List<AprilTagPoseObservation> m_observations = List.of();

    private FakeVision() {
      super(List.of());
    }

    @Override
    public List<AprilTagPoseObservation> getLatestObservations() {
      return m_observations;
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
    var clamped = FieldConstants.clampToFieldBounds(
        new Pose2d(-5.0, -5.0, Rotation2d.ZERO),
        RobotGeometryConstants.kRobotLengthWithBumpers,
        RobotGeometryConstants.kRobotWidthWithBumpers);

    double halfLength = RobotGeometryConstants.kRobotLengthWithBumpers.in(Meters) / 2.0;
    double halfWidth = RobotGeometryConstants.kRobotWidthWithBumpers.in(Meters) / 2.0;

    assertEquals(halfLength, clamped.getX(), kEpsilon);
    assertEquals(halfWidth, clamped.getY(), kEpsilon);
  }

  // MARK: - Pose

  /** The wheels having rolled straight ahead this far since the start, in metres. */
  private static OdometryObservation rolledForward(double distance, Time timestamp) {
    var wheels = Stream.generate(() -> new SwerveModulePosition(distance, Rotation2d.ZERO))
        .limit(4)
        .toArray(SwerveModulePosition[]::new);
    return new OdometryObservation(
        timestamp, wheels, Optional.empty(), Optional.empty(), Optional.empty());
  }

  @Test
  void theWheelsMoveThePoseAndTheCamerasOnlyCorrectIt() throws InterruptedException {
    var vision = new FakeVision();
    var robot = new FakeRobot(vision);
    robot.state.resetPose(new Pose2d(3.0, 4.0, Rotation2d.ZERO));
    // An observation from the instant of the reset is not believed.
    Thread.sleep(5);

    // Both from the same loop, so the camera's can only be placed if the odometry went in first.
    Time now = RobotController.getMeasureTime();
    robot.drive.odometryObservations = List.of(rolledForward(1.0, now));
    vision.m_observations = List.of(new AprilTagPoseObservation(
        VisionConstants.kCameras.get(0),
        new Pose3d(new Pose2d(4.3, 4.0, Rotation2d.ZERO)),
        now,
        Set.of(1, 2),
        0.02,
        0.3,
        new double[] { 2.0, 2.0 }));
    robot.state.periodic();

    double x = robot.state.getRobotPose().getX();
    assertTrue(x > 4.0 + 1e-6, "pulled towards what the camera saw, from where the wheels got to");
    assertTrue(x < 4.3, "but not all the way");
  }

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
      assertEquals(new Pose2d(5.0, 4.0, Rotation2d.PI), state.getRobotPose());

      setAlliance(AllianceStationID.BLUE_1);
      state.resetHeading();
      assertEquals(new Pose2d(5.0, 4.0, Rotation2d.ZERO), state.getRobotPose());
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

    pollTriggers();
    assertTrue(state.isPreparedToShoot());
    assertTrue(state.isPreparedToShootTrigger().getAsBoolean());

    m_robot.turret.setTarget(Degrees.of(90));

    pollTriggers();
    assertFalse(state.isPreparedToShoot(), "the turret has yet to move");
    // Which is why a shot may not be started on the trigger's word alone.
    assertTrue(state.isPreparedToShootTrigger().getAsBoolean(), "held through a brief dip");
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

    assertEquals(Degrees.of(1), state.getTurretAngle());
    assertEquals(Degrees.of(2), state.getHoodAngle());
    assertEquals(Degrees.of(3), state.getIntakePivotAngle());
    assertEquals(RPM.of(4), state.getFlywheelVelocity());
    assertEquals(RPM.of(5), state.getFeederVelocity());
    assertEquals(RPM.of(6), state.getIntakeRollerVelocity());
  }
}
