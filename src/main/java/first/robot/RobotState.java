package first.robot;

import static org.wpilib.units.Units.Feet;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Seconds;

import java.util.Optional;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.RobotController;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

import first.lib.util.GeometryUtil;
import first.robot.mechanism.drive.Drive;
import first.robot.mechanism.feeder.Feeder;
import first.robot.mechanism.flywheel.Flywheel;
import first.robot.mechanism.hood.Hood;
import first.robot.mechanism.indexer.Indexer;
import first.robot.mechanism.intake.IntakePivot;
import first.robot.mechanism.intake.IntakeRollers;
import first.robot.mechanism.turret.Turret;
import first.robot.mechanism.turret.TurretCameraMount;
import first.robot.mechanism.vision.apriltag.AprilTagVision;
import first.robot.util.Constants.RobotGeometryConstants;
import first.robot.util.FieldConstants;
import first.robot.util.PoseEstimator;
import first.robot.util.Tuning;
import first.robot.util.TurretSnapshot;

/**
 * Everything there is to know about the robot, in one place: what each mechanism measures, and what
 * follows from them together, such as where the turret is on the field or whether a shot is ready.
 *
 * <p>This is a read-only view on top of the mechanisms:
 *
 * <ul>
 *   <li>Commands read the robot from here, never from a mechanism. A command then does not need to
 *       know, or be given, the mechanism that a reading comes from.
 *   <li>Commands change the robot only by calling a mechanism, never through here. So the mechanisms
 *       passed to a command are exactly the ones it may change.
 * </ul>
 *
 * <p>Nothing here may therefore set a target or otherwise move a mechanism, and no mechanism may know
 * that this class exists.
 *
 * <p>The one exception is correcting where the robot is taken to be, with {@link #resetPose} and
 * {@link #resetHeading}. Those move nothing, so they need no mechanism.
 */
public class RobotState {
  private static final AngularVelocity kShootingFlywheelFloor = RPM.of(1200);

  // A pass only has to come down on the right side of the field, so it is taken as soon as it is close.
  private static final AngularVelocity kPassingFlywheelFloor = RPM.of(1600);
  private static final AngularVelocity kPassingFlywheelTolerance = RPM.of(500);

  /** How far to one side of the hub the robot must be to pass, or the hub is in the way. */
  private static final Distance kPassingHubClearance = Feet.of(2.5);

  private static final double kPoseBufferSeconds = 1.0;

  private final Drive m_drive;
  private final Turret m_turret;
  private final Hood m_hood;
  private final Flywheel m_flywheel;
  private final Feeder m_feeder;
  private final Indexer m_indexer;
  private final IntakePivot m_intakePivot;
  private final IntakeRollers m_intakeRollers;
  private final AprilTagVision m_vision;
  private final PoseEstimator m_poseEstimator;

  private final Trigger m_inAllianceZoneTrigger;
  private final Trigger m_isPassingTrigger;
  private final Trigger m_isPreparedToShootTrigger;

  private final Field2d m_field2d = new Field2d();

  private final TimeInterpolatableBuffer<Pose2d> m_robotPoseBuffer = TimeInterpolatableBuffer
      .createBuffer(kPoseBufferSeconds);

  /**
   * Built once, by {@code Robot}. Triggers belong to whatever scope creates them, and the ones here
   * have to outlive any one opmode.
   *
   * @param poseEstimator where the robot is. {@code Robot} feeds it, and nothing but this may reset it
   */
  public RobotState(
      Drive drive,
      Turret turret,
      Hood hood,
      Flywheel flywheel,
      Feeder feeder,
      Indexer indexer,
      IntakePivot intakePivot,
      IntakeRollers intakeRollers,
      AprilTagVision vision,
      PoseEstimator poseEstimator) {
    m_drive = drive;
    m_turret = turret;
    m_hood = hood;
    m_flywheel = flywheel;
    m_feeder = feeder;
    m_indexer = indexer;
    m_intakePivot = intakePivot;
    m_intakeRollers = intakeRollers;
    m_vision = vision;
    m_poseEstimator = poseEstimator;

    m_inAllianceZoneTrigger = new Trigger(this::inAllianceZone)
        .debounce(Seconds.of(0.2), DebounceType.FALLING);

    m_isPassingTrigger = RobotModeTriggers.teleop()
        .and(m_inAllianceZoneTrigger.negate())
        .and(() -> !Tuning.kForceHubTargeting.get());

    m_isPreparedToShootTrigger = new Trigger(this::isPreparedToShoot)
        .debounce(Seconds.of(0.1), DebounceType.FALLING);

    Tunables.publish("Field", m_field2d);
  }

  /**
   * Logs what the commands saw this loop. Call once the scheduler has run, since that is what updates
   * the triggers.
   */
  public void log() {
    Time timestamp = RobotController.getMeasureTime();
    Pose2d robotPose = getRobotPose();

    Logger.recordOutput("RobotState/Geometry/TurretPose", getTurretPose());
    Logger.recordOutput("RobotState/Odometry/FieldRelativeSpeeds", getFieldRelativeSpeeds());
    Logger.recordOutput("RobotState/Odometry/FieldRelativeTurretSpeeds", getFieldRelativeTurretSpeeds());
    Logger.recordOutput("RobotState/Odometry/RobotPose", getRobotPose());
    Logger.recordOutput("RobotState/Odometry/SimRobotPose", m_poseEstimator.getOdometryPose());

    differentiatePose(timestamp, robotPose).ifPresent(speeds -> {
      Logger.recordOutput("RobotState/Experimental/PoseDerivedRobotRelativeSpeeds", speeds);
      Logger.recordOutput("RobotState/Experimental/PoseDerivedFieldRelativeSpeeds",
          speeds.toFieldRelative(robotPose.getRotation()));
    });

    logTriggers();

    m_robotPoseBuffer.addSample(timestamp.in(Seconds), robotPose);
    m_field2d.setRobotPose(robotPose);
  }

  private void logTriggers() {
    Logger.recordOutput("RobotState/Triggers/InAllianceZone", m_inAllianceZoneTrigger.getAsBoolean());
    Logger.recordOutput("RobotState/Triggers/IsPreparedToShoot", m_isPreparedToShootTrigger.getAsBoolean());
    Logger.recordOutput("RobotState/Triggers/IsPassing", isPassing());
    Logger.recordOutput("RobotState/Triggers/IsPreparedToPass", isPreparedToPass());
  }

  /**
   * Differentiates the pose buffer, as a cross-check against the velocity the drivetrain reports.
   *
   * @return empty on the first cycle, or when two samples share a timestamp
   */
  private Optional<ChassisVelocities> differentiatePose(Time timestamp, Pose2d robotPose) {
    var previous = m_robotPoseBuffer.getInternalBuffer().lastEntry();
    if (previous == null) {
      return Optional.empty();
    }

    double dt = timestamp.in(Seconds) - previous.getKey();
    if (dt <= 0.0) {
      return Optional.empty();
    }

    Twist2d twist = robotPose.minus(previous.getValue()).log();
    return Optional.of(new ChassisVelocities(twist.dx / dt, twist.dy / dt, twist.dtheta / dt));
  }

  // MARK: - Pose

  public Pose2d getRobotPose() {
    return m_poseEstimator.getEstimatedPose();
  }

  /** Takes the robot to be at {@code pose}, whatever the estimate said before. */
  public void resetPose(Pose2d pose) {
    m_poseEstimator.resetPose(m_drive.getRawGyroAngle(), m_drive.getModulePositions(), pose);

    // A simulated field is rendered from the pose just teleported, and keeps a trail of recent poses
    // to render camera latency from that the teleport does not reach. Unless it is told, it spends
    // the next frame or two rendering the robot part way back to where it came from -- stamped after
    // the reset, so the filter cannot recognise those frames as stale and undoes the reset on the
    // strength of them. A no-op on a real robot.
    m_vision.resetRobotPose(pose);
  }

  /**
   * Takes the robot to be facing straight away from its own drivers, leaving its position alone.
   *
   * <p>A gyro only knows how far it has turned since boot, so without an auto or a camera to say
   * where the robot is, its heading is a guess: that it was set down facing away from the blue
   * drivers. This is how a driver corrects that guess, by pointing the robot the way they are looking
   * and saying so.
   */
  public void resetHeading() {
    resetPose(new Pose2d(getRobotPose().getTranslation(), FieldConstants.getAllianceForward()));
  }

  /** The robot pose projected forward by {@code seconds} of its current motion. */
  public Pose2d getExpRobotPose(double seconds) {
    return getRobotPose().plus(getRobotRelativeSpeeds().toTwist2d(seconds).exp());
  }

  public Pose2d getTurretPose(Pose2d robotPose) {
    return robotPose.plus(getRobotToTurretTransform());
  }

  public Pose2d getTurretPose() {
    return getTurretPose(getRobotPose());
  }

  public Pose2d getExpTurretPose(double seconds) {
    return getTurretPose(getExpRobotPose(seconds));
  }

  /**
   * The turret's field-relative position, orientation and velocity, projected forward by
   * {@code latency} so that a solution computed from it is aimed at where the robot will be once the
   * mechanisms have actually responded.
   */
  public TurretSnapshot getTurretSnapshot(Time latency) {
    Pose2d robotPose = getExpRobotPose(latency.in(Seconds));
    Translation2d turretGround = getTurretPose(robotPose).getTranslation();

    return new TurretSnapshot(
        // The robot pose is yaw-only, so the turret's height above the floor is just its height
        // above the robot origin.
        new Translation3d(
            turretGround.getX(),
            turretGround.getY(),
            RobotGeometryConstants.kRobotToTurret3d.getZ()),
        robotPose.getRotation(),
        getFieldRelativeTurretSpeeds(robotPose));
  }

  // MARK: - Turret geometry

  public Transform2d getRobotToTurretTransform() {
    return new Transform2d(RobotGeometryConstants.kRobotToTurret, new Rotation2d(getTurretAngle()));
  }

  public Transform3d getRobotToTurretTransform3d() {
    return new Transform3d(RobotGeometryConstants.kRobotToTurret3d,
        GeometryUtil.rotation3dFromYaw(getTurretAngle()));
  }

  public Transform3d getRobotToTurretCamera() {
    return TurretCameraMount.robotToCamera(getTurretAngle());
  }

  // MARK: - Velocity

  public ChassisVelocities getRobotRelativeSpeeds() {
    return m_drive.getRobotRelativeSpeeds();
  }

  public ChassisVelocities getFieldRelativeSpeeds() {
    return getRobotRelativeSpeeds().toFieldRelative(getRobotPose().getRotation());
  }

  public ChassisVelocities getFieldRelativeTurretSpeeds() {
    return getFieldRelativeTurretSpeeds(getRobotPose());
  }

  /**
   * The field-relative velocity of the turret pivot, which differs from the chassis's whenever the
   * chassis is rotating: the pivot rides on a lever arm, so it sweeps even in place.
   *
   * @param robotPose the pose to answer for, which may be a projected one. Its heading turns both the
   *     chassis velocity and the lever arm into the field frame
   */
  public ChassisVelocities getFieldRelativeTurretSpeeds(Pose2d robotPose) {
    ChassisVelocities robotSpeeds = getRobotRelativeSpeeds().toFieldRelative(robotPose.getRotation());

    // v = omega x r, with r the mounting offset rotated into the field frame.
    Translation2d leverArm = RobotGeometryConstants.kRobotToTurret.rotateBy(robotPose.getRotation());

    return robotSpeeds.plus(new ChassisVelocities(
        -leverArm.getY() * robotSpeeds.omega,
        leverArm.getX() * robotSpeeds.omega,
        0.0));
  }

  // MARK: - Mechanisms

  public Angle getTurretAngle() {
    return m_turret.getCurrentMeasurement();
  }

  public Angle getHoodAngle() {
    return m_hood.getCurrentMeasurement();
  }

  public AngularVelocity getFlywheelVelocity() {
    return m_flywheel.getCurrentMeasurement();
  }

  public AngularVelocity getFeederVelocity() {
    return m_feeder.getCurrentMeasurement();
  }

  public AngularVelocity getIndexerVelocity() {
    return m_indexer.getCurrentMeasurement();
  }

  public Angle getIntakePivotAngle() {
    return m_intakePivot.getCurrentMeasurement();
  }

  public AngularVelocity getIntakeRollerVelocity() {
    return m_intakeRollers.getCurrentMeasurement();
  }

  // MARK: - Conditions

  /** Whether the flywheel, hood and turret are all where they were last told to be, right now. */
  public boolean isPreparedToShoot() {
    return m_flywheel.isNearTarget()
        && m_hood.isNearTarget()
        && m_turret.isNearTarget()
        && m_flywheel.getTarget().filter(target -> target.gt(kShootingFlywheelFloor)).isPresent();
  }

  /** {@link #isPreparedToShoot()}, held for a moment so that a brief dip does not end a shot. */
  public Trigger isPreparedToShootTrigger() {
    return m_isPreparedToShootTrigger;
  }

  /**
   * Whether shots are passes back to the alliance's own side, rather than at the hub. They are whenever
   * the robot is outside its alliance zone, except in auto.
   */
  public boolean isPassing() {
    return m_isPassingTrigger.getAsBoolean();
  }

  /** Whether a pass let go right now would land about where it should, without hitting the hub. */
  public boolean isPreparedToPass() {
    double yFromHub = getRobotPose().getY() - FieldConstants.getHubPosition2d().getY();

    return m_turret.isNearTarget()
        && m_flywheel.isNearTarget(kPassingFlywheelTolerance)
        && getFlywheelVelocity().gt(kPassingFlywheelFloor)
        && Math.abs(yFromHub) > kPassingHubClearance.in(Meters);
  }

  /** Whether to start letting fuel go: whichever of the two kinds of shot this is, it is ready now. */
  public boolean isReadyToFire() {
    return isPassing() ? isPreparedToPass() : isPreparedToShoot();
  }

  /** Whether to go on letting fuel go. Shots at the hub ride out a brief dip. */
  public boolean isReadyToKeepFiring() {
    return isPassing() ? isPreparedToPass() : m_isPreparedToShootTrigger.getAsBoolean();
  }

  public Trigger inAllianceZoneTrigger() {
    return m_inAllianceZoneTrigger;
  }

  /** Whether the robot is between its own hub and its own drivers. The blue wall is at +X. */
  public boolean inAllianceZone() {
    double hubX = FieldConstants.getHubPosition3d().getX();
    double robotX = getRobotPose().getX();

    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.BLUE
        ? robotX > hubX
        : robotX < hubX;
  }
}
