package first.robot.mechanism;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import first.robot.mechanism.drive.TunerConstants;

/**
 * The physical description of everything on the robot that is not the drivetrain, which has
 * {@link TunerConstants}: which motor is which, how each is geared, and how hard and how far it may
 * go.
 *
 * <p>Like that file, every value here belongs to one particular robot. These are the G3-2026 robot's,
 * from the last branch its team worked on ({@code perhaps-finally-the-loop-overruns-will-stop},
 * September 2026).
 *
 * <p>Gains are deliberately absent, so a mechanism does not move until it has been given some: see
 * {@code TuningState}. What is here for the controller is only what describes the mechanism rather
 * than its tuning, such as which way gravity pulls on it.
 */
public final class MechanismConstants {
  private MechanismConstants() {
  }

  // MARK: - CAN ids

  // Unique across the whole robot, drivetrain included, rather than only within a bus: an id that
  // means one motor wherever it is seen cannot become two motors when a device changes bus.

  public static final int kIntakePivotId = 23;
  public static final int kIntakeRollersId = 24;
  public static final int kHoodId = 26;
  public static final int kFlywheelLeaderId = 28;
  public static final int kFlywheelFollowerId = 29;
  public static final int kTurretId = 30;
  public static final int kFeederLeaderId = 34;
  public static final int kFeederFollowerId = 36;

  // MARK: - Turret

  /**
   * How far the turret may turn, with zero pointing the bore straight ahead.
   *
   * <p>Exactly one turn, so there is always one way to point in any direction and never two.
   */
  public static final Angle kTurretMinAngle = Degrees.of(-90);
  public static final Angle kTurretMaxAngle = Degrees.of(270);

  public static TalonFXConfiguration turretConfig() {
    var config = config((60.0 / 12.0) * (82.0 / 10.0), NeutralModeValue.Brake, Amps.of(60));
    config.CurrentLimits.withSupplyCurrentLimit(Amps.of(40)).withSupplyCurrentLimitEnable(true);
    config.ClosedLoopRamps.withTorqueClosedLoopRampPeriod(Seconds.of(0.05));
    limitTravel(config, kTurretMinAngle, kTurretMaxAngle);
    return config;
  }

  // MARK: - Hood

  /** Zero is the hood's lower stop. */
  public static TalonFXConfiguration hoodConfig() {
    var config = config(14.0 * 19.0, NeutralModeValue.Brake, Amps.of(40));
    config.ClosedLoopRamps.withTorqueClosedLoopRampPeriod(Seconds.of(0.05));
    config.Slot0
        .withGravityType(GravityTypeValue.Arm_Cosine)
        // From horizontal to the hood's centre of mass, when the hood is at zero.
        .withGravityArmPositionOffset(Degrees.of(11))
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
    limitTravel(config, Degrees.of(0), Degrees.of(40));
    return config;
  }

  // MARK: - Flywheel

  /** For both motors. The follower faces the leader across the wheel, so it turns the other way. */
  public static TalonFXConfiguration flywheelConfig() {
    return config(1.0, NeutralModeValue.Coast, Amps.of(120));
  }

  // MARK: - Feeder

  /** For both motors, which are mounted the same way round. */
  public static TalonFXConfiguration feederConfig() {
    var config = config(2.0, NeutralModeValue.Coast, Amps.of(120));
    config.CurrentLimits.withSupplyCurrentLimit(Amps.of(40)).withSupplyCurrentLimitEnable(true);
    return config;
  }

  // MARK: - Intake

  /** Zero is fully deployed, against the lower stop, with the arm level. */
  public static TalonFXConfiguration intakePivotConfig() {
    var config = config(
        (50.0 / 12.0) * (60.0 / 20.0) * (48.0 / 16.0), NeutralModeValue.Brake, Amps.of(50));
    config.MotorOutput.withInverted(InvertedValue.Clockwise_Positive);
    config.Slot0.withGravityType(GravityTypeValue.Arm_Cosine);
    limitTravel(config, Degrees.of(0), Degrees.of(70));
    return config;
  }

  public static TalonFXConfiguration intakeRollersConfig() {
    var config = config(1.0, NeutralModeValue.Coast, Amps.of(90));
    config.CurrentLimits.withSupplyCurrentLimit(Amps.of(30)).withSupplyCurrentLimitEnable(true);
    return config;
  }

  // MARK: - Shared

  /**
   * What every motor here has to say about itself.
   *
   * @param rotorToMechanismRatio motor turns per turn of the mechanism, so that everything above the
   *                              motor controller can speak in mechanism angles
   * @param currentLimit          the most current the motor may carry, set both as the stator limit
   *                              and as the ceiling on what a torque-current loop may ask for
   */
  private static TalonFXConfiguration config(
      double rotorToMechanismRatio, NeutralModeValue neutralMode, Current currentLimit) {
    var config = new TalonFXConfiguration();
    config.Feedback.withSensorToMechanismRatio(rotorToMechanismRatio);
    config.MotorOutput.withNeutralMode(neutralMode)
        .withInverted(InvertedValue.CounterClockwise_Positive);
    config.CurrentLimits.withStatorCurrentLimit(currentLimit).withStatorCurrentLimitEnable(true);
    config.TorqueCurrent.withPeakForwardTorqueCurrent(currentLimit)
        .withPeakReverseTorqueCurrent(currentLimit.unaryMinus());
    return config;
  }

  /** Both angles are measured from the mechanism's own zero. */
  private static void limitTravel(TalonFXConfiguration config, Angle min, Angle max) {
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(min).withReverseSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(max).withForwardSoftLimitEnable(true);
  }
}
