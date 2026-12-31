// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static first.robot.util.Constants.ElectricalConstants.BROWNOUT_RECOVERY_VOLTAGE;
import static first.robot.util.Constants.ElectricalConstants.BROWNOUT_VOLTAGE;
import static first.robot.util.Constants.ElectricalConstants.DRIVE_BUS;
import static first.robot.util.Constants.ElectricalConstants.MECHANISM_BUS;

import java.net.InetAddress;
import java.net.UnknownHostException;
import java.util.ArrayList;
import java.util.function.Supplier;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.RobotController;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;

import first.lib.auto.AutoSelection;
import first.lib.mechanism.angle.AngleMechanismIO;
import first.lib.mechanism.angle.TalonFXAngleMechanismIO;
import first.lib.mechanism.angle.TalonFXFusedCANcoderAngleMechanismIO;
import first.lib.mechanism.angularvelocity.AngularVelocityMechanismIO;
import first.lib.mechanism.angularvelocity.TalonFXAngularVelocityMechanismIO;
import first.lib.mechanism.sim.MechanismModel;
import first.lib.tuning.TrackedTunables;
import first.lib.util.LoggedTracer;
import first.lib.util.SchedulerLogger;
import first.robot.mechanism.MechanismConstants;
import first.robot.mechanism.drive.Drive;
import first.robot.mechanism.drive.GyroIO;
import first.robot.mechanism.drive.GyroIOPigeon2;
import first.robot.mechanism.drive.SwerveModuleIO;
import first.robot.mechanism.drive.SwerveModuleIOSim;
import first.robot.mechanism.drive.SwerveModuleIOTalonFX;
import first.robot.mechanism.drive.TunerConstants;
import first.robot.mechanism.feeder.Feeder;
import first.robot.mechanism.flywheel.Flywheel;
import first.robot.mechanism.hood.Hood;
import first.robot.mechanism.indexer.Indexer;
import first.robot.mechanism.intake.IntakePivot;
import first.robot.mechanism.intake.IntakeRollers;
import first.robot.mechanism.turret.Turret;
import first.robot.mechanism.turret.TurretCameraMount;
import first.robot.mechanism.vision.apriltag.AprilTagCameraConfig;
import first.robot.mechanism.vision.apriltag.AprilTagCameraIOReplay;
import first.robot.mechanism.vision.apriltag.AprilTagVision;
import first.robot.mechanism.vision.apriltag.AprilTagVisionFactory;
import first.robot.mechanism.vision.apriltag.AprilTagVisionProcessor;
import first.robot.mechanism.vision.apriltag.RobotHeadingSource;
import first.robot.mechanism.vision.apriltag.photonvision.AprilTagVisionFactoryPhotonVision;
import first.robot.mode.DynamicAutoMode;
import first.robot.util.Constants;
import first.robot.util.Constants.RobotModeConstants.Mode;
import first.robot.util.Constants.VisionConstants;
import first.robot.util.PoseEstimator;
import first.robot.util.Tuning;

/**
 * A {@link LoggedOpModeRobot}: AdvantageKit drives the main loop, and what the robot does in a
 * given mode comes from an opmode the driver station selects by name. The base class finds them for
 * itself, by scanning this package and its subpackages for the annotations they carry. They are in
 * {@code first.robot.mode}.
 *
 * <p>What is left here is what outlives any one of them: the mechanisms, the view of them that
 * commands read, and the periodic callbacks below. Bindings made in this constructor (while the robot is disabled and no
 * opmode is selected) land in the scheduler's global binding scope, whereas anything an opmode
 * binds is scoped to that opmode and dropped when another one is selected. That is the reason the
 * driver controls and the auto routines sit in the opmodes rather than here: selecting a different
 * mode on the driver station takes their bindings with it.
 */
public class Robot extends LoggedOpModeRobot {
  public final Drive drive;
  public final Flywheel flywheel;
  public final Turret turret;
  public final Hood hood;
  public final Feeder feeder;
  public final Indexer indexer;
  public final IntakePivot intakePivot;
  public final IntakeRollers intakeRollers;
  public final AprilTagVision vision;
  public final RobotState state;

  /** The auto picked on the dashboard. {@link DynamicAutoMode} is what runs it. */
  public final AutoSelection autoSelection;

  private final AprilTagVisionProcessor visionProcessor;
  private final PoseEstimator poseEstimator;
  private final RobotGeometryViz geometryViz;

  public Robot() {
    // AdvantageKit must be configured and started before anything else is constructed, so that IO
    // implementations can log or replay their first set of inputs on the very first cycle.
    configureLogging();
    RobotController.setBrownoutVoltages(BROWNOUT_VOLTAGE, BROWNOUT_RECOVERY_VOLTAGE);

    drive = new Drive(
        createGyroIO(),
        createSwerveModuleIO(TunerConstants.kFrontLeft),
        createSwerveModuleIO(TunerConstants.kFrontRight),
        createSwerveModuleIO(TunerConstants.kBackLeft),
        createSwerveModuleIO(TunerConstants.kBackRight));
    flywheel = new Flywheel(createFlywheelIO());
    turret = new Turret(createTurretIO());
    // Nothing on the robot can tell where the turret is when it is switched on, so it is put at its home
    // by hand first and taken to be there.
    turret.zero();
    hood = new Hood(createHoodIO());
    feeder = new Feeder(createFeederIO());
    indexer = new Indexer(createIndexerIO());
    intakePivot = new IntakePivot(createIntakePivotIO());
    intakeRollers = new IntakeRollers(createIntakeRollersIO());

    poseEstimator = new PoseEstimator(drive.getKinematics(), Tuning.kOdometryTiltCompensation, Tuning.kWallClamp);

    Field field = Fields.DEFAULT_FIELD.loadField();

    // Updated after the turret, which registered its own update as it was built, and before the cameras.
    var turretCameraMount = new TurretCameraMount(turret::getCurrentMeasurement);
    Scheduler.getDefault().addPeriodic(turretCameraMount::update);

    var cameras = new ArrayList<>(VisionConstants.kCameras);
    cameras.add(new AprilTagCameraConfig(
        VisionConstants.kTurretCameraName, turretCameraMount, VisionConstants.kTurretCameraStdDevScale));

    // The two poses handed over here are deliberately different. A single-tag solve wants the best
    // heading available, which is the fused estimate: the trig solve returns the heading it was
    // given, so an observation built on the estimate disagrees with it about rotation by nothing and
    // leaves heading to the multi-tag solves that can actually measure it. The simulated cameras,
    // on the other hand, must be posed from odometry, because rendering sightings from the
    // vision-corrected pose would only ever confirm the correction they were rendered from.
    vision = createVisionFactory(
        field,
        () -> poseEstimator.getEstimatedPose().getRotation(),
        poseEstimator::getOdometryPose)
        .createVision(cameras);

    // The same layout instance the cameras solve against: a filter judging their observations by
    // another copy could be judging them by the wrong field.
    //
    // The velocity is the drivetrain's own, not the one implied by the estimate. The filter uses it to
    // price timestamp error, and reading it from the estimate would make how much an observation is
    // trusted depend on the estimate that observation is about to correct.
    visionProcessor = new AprilTagVisionProcessor(
        field,
        drive::getRobotRelativeSpeeds,
        Tuning.kSingleTagEstimation,
        Tuning.kEnableVisionObservations,
        poseEstimator::addVisionObservation);

    state = new RobotState(
        drive,
        turret,
        hood,
        flywheel,
        feeder,
        indexer,
        intakePivot,
        intakeRollers,
        vision,
        poseEstimator);
    geometryViz = new RobotGeometryViz(state);

    autoSelection = new AutoSelection("Auto", DynamicAutoMode.kPresets.getFirst().steps());

    Runnable tracedUpdateOdometry = () -> LoggedTracer.traced("Robot.updateOdometry", this::updateOdometry);

    // The mechanisms registered their own updates as they were built, so this runs after them. The
    // scheduler then polls triggers and runs commands, which therefore see this loop's pose.
    Scheduler.getDefault().addPeriodic(tracedUpdateOdometry);
    Scheduler.getDefault().addPeriodic(TrackedTunables::refresh);
    Scheduler.getDefault().addPeriodic(Tuning::logToggles);
  }

  /**
   * How AprilTag cameras are read in the current mode.
   *
   * <p>Each mode names its own factory, and they are free to disagree: a robot reading its cameras
   * some other way would change only the {@code REAL} line and go on being simulated by
   * PhotonVision's tooling. See {@link AprilTagVisionFactory}.
   *
   * @param field                   the tag layout the cameras solve against, and in simulation the
   *                                layout that gets rendered
   * @param headingSource           the robot heading single-tag solves need
   * @param groundTruthPoseSupplier where the robot really is, used only in simulation
   */
  private static AprilTagVisionFactory createVisionFactory(
      Field field,
      RobotHeadingSource headingSource,
      Supplier<Pose2d> groundTruthPoseSupplier) {
    return switch (Constants.RobotModeConstants.CURRENT_MODE) {
      case REAL -> AprilTagVisionFactoryPhotonVision.real(field, headingSource);

      case SIM -> AprilTagVisionFactoryPhotonVision.simulated(field, headingSource, groundTruthPoseSupplier);

      // Replay reads nothing, since the log supplies the inputs, and must not construct a real
      // camera: that would open NetworkTables subscriptions and run a coprocessor version check for
      // values that are about to be overwritten from the log.
      case REPLAY -> AprilTagCameraIOReplay::new;
    };
  }

  /** The gyro for the current mode. Simulation runs without one and lets odometry infer heading. */
  private static GyroIO createGyroIO() {
    return Constants.RobotModeConstants.CURRENT_MODE == Mode.REAL
        ? new GyroIOPigeon2(TunerConstants.kPigeonId, DRIVE_BUS)
        : new GyroIO() {
        };
  }

  private static AngularVelocityMechanismIO createFlywheelIO() {
    return createAngularVelocityIO(
        new TalonFXAngularVelocityMechanismIO(
            MechanismConstants.kFlywheelLeaderId, MECHANISM_BUS, MechanismConstants.flywheelConfig())
            .withFollower(MechanismConstants.kFlywheelFollowerId, MotorAlignmentValue.Opposed),
        MechanismConstants.flywheelModel());
  }

  private static AngleMechanismIO createTurretIO() {
    var io = new TalonFXAngleMechanismIO(
        MechanismConstants.kTurretId, MECHANISM_BUS, MechanismConstants.turretConfig());
    return Constants.RobotModeConstants.CURRENT_MODE == Mode.SIM
        ? io.withSimModel(MechanismConstants.turretModel())
        : io;
  }

  private static AngleMechanismIO createHoodIO() {
    var io = new TalonFXFusedCANcoderAngleMechanismIO(
        MechanismConstants.kHoodId,
        MechanismConstants.kHoodEncoderId,
        MECHANISM_BUS,
        MechanismConstants.hoodConfig());
    return Constants.RobotModeConstants.CURRENT_MODE == Mode.SIM
        ? io.withSimModel(MechanismConstants.hoodModel())
        : io;
  }

  private static AngularVelocityMechanismIO createFeederIO() {
    return createAngularVelocityIO(
        new TalonFXAngularVelocityMechanismIO(
            MechanismConstants.kFeederLeaderId, MECHANISM_BUS, MechanismConstants.feederConfig())
            .withFollower(MechanismConstants.kFeederFollowerId, MotorAlignmentValue.Aligned),
        MechanismConstants.feederModel());
  }

  private static AngularVelocityMechanismIO createIndexerIO() {
    return createAngularVelocityIO(
        new TalonFXAngularVelocityMechanismIO(
            MechanismConstants.kIndexerId, MECHANISM_BUS, MechanismConstants.indexerConfig()),
        MechanismConstants.indexerModel());
  }

  private static AngleMechanismIO createIntakePivotIO() {
    var io = new TalonFXFusedCANcoderAngleMechanismIO(
        MechanismConstants.kIntakePivotId,
        MechanismConstants.kIntakePivotEncoderId,
        MECHANISM_BUS,
        MechanismConstants.intakePivotConfig(),
        MechanismConstants.intakePivotEncoderConfig());
    return Constants.RobotModeConstants.CURRENT_MODE == Mode.SIM
        ? io.withSimModel(MechanismConstants.intakePivotModel())
        : io;
  }

  private static AngularVelocityMechanismIO createIntakeRollersIO() {
    return createAngularVelocityIO(
        new TalonFXAngularVelocityMechanismIO(
            MechanismConstants.kIntakeRollersId, MECHANISM_BUS, MechanismConstants.intakeRollersConfig()),
        MechanismConstants.intakeRollersModel());
  }

  /** @param model only for simulation */
  private static AngularVelocityMechanismIO createAngularVelocityIO(
      TalonFXAngularVelocityMechanismIO io, MechanismModel model) {
    return Constants.RobotModeConstants.CURRENT_MODE == Mode.SIM
        ? io.withSimModel(model)
        : io;
  }

  private static SwerveModuleIO createSwerveModuleIO(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants) {
    return Constants.RobotModeConstants.CURRENT_MODE == Mode.REAL
        ? new SwerveModuleIOTalonFX(constants)
        : new SwerveModuleIOSim(constants);
  }

  /**
   * Starts AdvantageKit: stamps the log with what built it, then picks where the log goes for the
   * current mode.
   *
   * <p>The metadata is what makes a log traceable back to the code that produced it. It comes from
   * {@link BuildConstants}, which the build regenerates from git, so a log found later can be
   * replayed against the exact commit that wrote it -- and says so when that commit had uncommitted
   * changes, which is the one case where the SHA is not the whole story.
   */
  private void configureLogging() {
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata(
        "GitDirty",
        switch (BuildConstants.DIRTY) {
          case 0 -> "All changes committed";
          case 1 -> "Uncommitted changes";
          default -> "Unknown";
        });
    try {
      Logger.recordMetadata(
          "Hostname", InetAddress.getLocalHost().getHostName().replaceAll("\\.local$", ""));
    } catch (UnknownHostException e) {
      Logger.recordMetadata("Hostname", "Unknown");
    }
    switch (Constants.RobotModeConstants.CURRENT_MODE) {
      case REAL -> {
        // Log to a USB stick ("/U/logs") and publish live data to NetworkTables.
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
      }
      case SIM -> Logger.addDataReceiver(new NT4Publisher());
      case REPLAY -> {
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
      }
    }

    Logger.start();
  }

  @Override
  public void robotPeriodic() {
    LoggedTracer.reset();

    LoggedTracer.traced("Scheduler.run", Scheduler.getDefault()::run);
    LoggedTracer.traced("RobotState.log", state::log);
    LoggedTracer.traced("RobotGeometryViz.periodic", geometryViz::periodic);

    SchedulerLogger.log(Scheduler.getDefault());

    // Every span opened this loop should have been closed by now, so anything still open never
    // reached its endTrace -- an early return or a thrown exception in between. Dropping them here
    // keeps a leaked span from swallowing the next loop's measurements as children of itself, and
    // publishes the offenders so the mistake is visible.
    LoggedTracer.clearTraces();
  }

  private void updateOdometry() {
    // Odometry first, so that what the cameras saw is placed against where the robot has got to.
    drive.getOdometryObservations().forEach(poseEstimator::addOdometryObservation);
    visionProcessor.process(vision.getLatestObservations());
  }
}
