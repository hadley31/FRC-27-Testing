package first.robot;

import static org.wpilib.units.Units.RPM;

import java.util.List;

import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Force;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Voltage;

import first.lib.mechanism.Gains;
import first.lib.mechanism.angle.AngleMechanismIO;
import first.lib.mechanism.angle.AngleMechanismInputsAutoLogged;
import first.lib.mechanism.angularvelocity.AngularVelocityMechanismIO;
import first.lib.mechanism.angularvelocity.AngularVelocityMechanismInputsAutoLogged;
import first.lib.tuning.TrackedTunables;
import first.robot.mechanism.drive.Drive;
import first.robot.mechanism.drive.GyroIO;
import first.robot.mechanism.drive.SwerveModuleIO;
import first.robot.mechanism.drive.SwerveModuleIOInputsAutoLogged;
import first.robot.mechanism.feeder.Feeder;
import first.robot.mechanism.flywheel.Flywheel;
import first.robot.mechanism.hood.Hood;
import first.robot.mechanism.indexer.Indexer;
import first.robot.mechanism.intake.IntakePivot;
import first.robot.mechanism.intake.IntakeRollers;
import first.robot.mechanism.turret.Turret;
import first.robot.mechanism.vision.apriltag.AprilTagVision;
import first.robot.util.PoseEstimator;

/**
 * The robot's mechanisms with no hardware behind them, and the state built on top of them.
 *
 * <p>Nothing moves by itself. A test says what the mechanisms measure, through their inputs or with
 * {@link #moveToTargets()}, and where the robot is, with {@link RobotState#resetPose}.
 */
public final class FakeRobot {
  public final FakeDrive drive;
  public final Turret turret;
  public final Hood hood;
  public final Flywheel flywheel;
  public final Feeder feeder;
  public final Indexer indexer;
  public final IntakePivot intakePivot;
  public final IntakeRollers intakeRollers;
  public final RobotState state;

  private final StubVelocityIO m_feederIO = new StubVelocityIO();
  private final StubVelocityIO m_indexerIO = new StubVelocityIO();

  public FakeRobot() {
    this(new AprilTagVision(List.of()));
  }

  public FakeRobot(AprilTagVision vision) {
    // Each mechanism claims tunables named after itself, and a second one of the same name throws.
    TrackedTunables.reset();

    drive = new FakeDrive();
    turret = new Turret(new StubAngleIO());
    hood = new Hood(new StubAngleIO());
    flywheel = new Flywheel(new StubVelocityIO());
    feeder = new Feeder(m_feederIO);
    indexer = new Indexer(m_indexerIO);
    intakePivot = new IntakePivot(new StubAngleIO());
    intakeRollers = new IntakeRollers(new StubVelocityIO());

    // Tilt compensation and the wall clamp are off so that a posed pose comes back unchanged.
    var poseEstimator = new PoseEstimator(drive.getKinematics(), () -> false, () -> false);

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
  }

  /** What has to happen once in a test class before one of these is built. */
  public static void initializeHal() {
    // RobotState publishes tunables and network booleans, so the HAL has to be up. AdvantageKit's
    // conduit reads telemetry over the system server's NetworkTables instance and segfaults if it is
    // touched before the driver station has been refreshed once.
    HAL.initialize();
    // Until the robot program says it has started, WPILib does not say which mode the robot is in.
    org.wpilib.driverstation.RobotState.observeUserProgramStarting();
    DriverStationBackend.refreshData();
  }

  /** Enables or disables the robot. A command that requires a mechanism only runs while enabled. */
  public static void setEnabled(boolean enabled) {
    DriverStationSim.setDsAttached(enabled);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  /** Has the turret, hood and flywheel measure exactly what they were last told to do. */
  public void moveToTargets() {
    turret.getTarget().ifPresent(target -> turret.getInputs().currentAngle = target);
    hood.getTarget().ifPresent(target -> hood.getInputs().currentAngle = target);
    flywheel.getTarget().ifPresent(target -> flywheel.getInputs().currentAngularVelocity = target);
  }

  /** Whether fuel is currently being moved into the shooter, which takes the feeder and the indexer. */
  public boolean isFeeding() {
    return m_feederIO.m_commanded.gt(RPM.zero()) && m_indexerIO.m_commanded.gt(RPM.zero());
  }

  /** Whether fuel is currently being moved back out. */
  public boolean isUnjamming() {
    return m_feederIO.m_commanded.lt(RPM.zero()) && m_indexerIO.m_commanded.lt(RPM.zero());
  }

  /** A {@link Drive} with stubbed IO, whose reported velocity the test can pose. */
  public static final class FakeDrive extends Drive {
    public ChassisVelocities robotRelativeSpeeds = new ChassisVelocities();

    private FakeDrive() {
      super(new GyroIO() {
      }, new StubModuleIO(), new StubModuleIO(), new StubModuleIO(), new StubModuleIO());
    }

    @Override
    public ChassisVelocities getRobotRelativeSpeeds() {
      return robotRelativeSpeeds;
    }
  }

  /** A module that never moves: stopped, pointed straight ahead, and reporting no odometry. */
  private static final class StubModuleIO implements SwerveModuleIO {
    @Override
    public void updateInputs(SwerveModuleIOInputsAutoLogged inputs) {
    }

    @Override
    public void setDriveVelocity(LinearVelocity velocity, Force tractionForce) {
    }

    @Override
    public void setSteerPosition(Rotation2d position) {
    }

    @Override
    public void halt() {
    }
  }

  private static final class StubAngleIO implements AngleMechanismIO {
    @Override
    public void updateInputs(AngleMechanismInputsAutoLogged inputs) {
    }

    @Override
    public void setTargetAngle(Angle angle) {
    }

    @Override
    public Angle zero(Angle home) {
      return Units.Degrees.zero();
    }

    @Override
    public Angle getConfiguredZeroOffset() {
      return Units.Degrees.zero();
    }

    @Override
    public void setZeroOffset(Angle offset) {
    }

    @Override
    public Gains getConfiguredGains() {
      return Gains.kZero;
    }

    @Override
    public void setGains(Gains gains) {
    }

    @Override
    public void setVoltage(Voltage voltage) {
    }

    @Override
    public void setCurrent(Current current) {
    }

    @Override
    public void halt() {
    }
  }

  private static final class StubVelocityIO implements AngularVelocityMechanismIO {
    private AngularVelocity m_commanded = RPM.zero();

    @Override
    public void updateInputs(AngularVelocityMechanismInputsAutoLogged inputs) {
    }

    @Override
    public void setTargetAngularVelocity(AngularVelocity velocity) {
      m_commanded = velocity;
    }

    @Override
    public Gains getConfiguredGains() {
      return Gains.kZero;
    }

    @Override
    public void setGains(Gains gains) {
    }

    @Override
    public void setVoltage(Voltage voltage) {
    }

    @Override
    public void setCurrent(Current current) {
    }

    @Override
    public void halt() {
      m_commanded = RPM.zero();
    }
  }
}
