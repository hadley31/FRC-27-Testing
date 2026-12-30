package first.robot.mechanism;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import first.lib.mechanism.sim.ArmModel;
import first.lib.mechanism.sim.FlywheelModel;
import first.lib.mechanism.sim.MechanismModel;
import first.robot.mechanism.drive.TunerConstants;

/**
 * The physical description of everything on the robot that is not the drivetrain, which has
 * {@link TunerConstants}: which motor is which, how each is geared, how hard and how far it may go, and
 * the gains that get it there.
 *
 * <p>Like that file, every value here belongs to one particular robot. These are the G3-2026 robot's, as
 * it last competed ({@code event-grits}, October 2026), and {@code Robot2026ConstantsTest} holds them to
 * that.
 *
 * <p>Gains are in amps, per rotation of the mechanism. Where the 2026 robot tuned in volts instead, they
 * are worked out from its voltages here: see {@link #ampsPerRotationPerSecond}.
 */
public final class MechanismConstants {
  private MechanismConstants() {
  }

  // MARK: - CAN ids

  // Unique across the whole robot, drivetrain included, rather than only within a bus: an id that
  // means one motor wherever it is seen cannot become two motors when a device changes bus.

  public static final int kIntakePivotId = 23;
  public static final int kIntakeRollersId = 24;
  public static final int kIntakePivotEncoderId = 25;
  public static final int kHoodId = 26;
  public static final int kHoodEncoderId = 27;
  public static final int kFlywheelLeaderId = 28;
  public static final int kFlywheelFollowerId = 29;
  public static final int kTurretId = 30;
  // 31 and 32 are the CANcoders on the turret, which nothing reads. The 2026 robot logged the first and
  // had stopped using the second.
  public static final int kIndexerId = 33;
  public static final int kFeederLeaderId = 34;
  public static final int kFeederFollowerId = 36;

  // MARK: - From volts to amps

  // The 2026 robot ran its rollers, its indexer and its pivot by voltage, while every mechanism here is
  // run by current. The two correspond exactly: a motor given a voltage draws current in proportion to
  // how far it is below the speed that voltage would run it at with nothing to push against. That is a
  // speed controller with only a kP. So asking for that speed, with that kP, draws the same current at
  // every speed as the voltage did.

  private static final DCMotor kMotor = DCMotor.getKrakenX60Foc(1);

  /** The speed a mechanism runs at on {@code voltage} with nothing in its way. */
  private static AngularVelocity freeSpeed(Voltage voltage, double ratio) {
    return RadiansPerSecond.of(kMotor.Kv * voltage.in(Volts) / ratio);
  }

  /** How much less a motor draws, on a fixed voltage, for each rotation per second its mechanism gains. */
  private static double ampsPerRotationPerSecond(double ratio) {
    double voltsPerRotationPerSecond = 2 * Math.PI * ratio / kMotor.Kv;
    return voltsPerRotationPerSecond / kMotor.R;
  }

  /** What a motor that is standing still draws on {@code voltage}. */
  private static double amps(Voltage voltage) {
    return voltage.in(Volts) / kMotor.R;
  }

  // MARK: - Turret

  /**
   * How far the turret may turn, with zero pointing the bore straight ahead.
   *
   * <p>Exactly one turn, so there is always one way to point in any direction and never two.
   */
  public static final Angle kTurretMinAngle = Degrees.of(-90);
  public static final Angle kTurretMaxAngle = Degrees.of(270);

  /** Where the turret has to be when the robot is switched on: pointing left, by hand. */
  public static final Angle kTurretHomeAngle = Degrees.of(90);

  private static final double kTurretRatio = (60.0 / 12.0) * (82.0 / 10.0);

  public static final Angle kTurretTolerance = Degrees.of(5);

  /** The gains only suit a turret that follows a profile, so the two have to change together. */
  public static TalonFXConfiguration turretConfig() {
    var config = config(kTurretRatio, NeutralModeValue.Brake, Amps.of(60));
    config.CurrentLimits.withSupplyCurrentLimit(Amps.of(40)).withSupplyCurrentLimitEnable(true);
    config.ClosedLoopRamps.withTorqueClosedLoopRampPeriod(Seconds.of(0.05));
    config.Slot0.withKS(5).withKP(7000).withKD(80)
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);
    config.MotionMagic
        .withMotionMagicCruiseVelocity(8)
        .withMotionMagicAcceleration(9);
    limitTravel(config, kTurretMinAngle, kTurretMaxAngle);
    return config;
  }

  /** Only for simulation. Its inertia is an estimate from the 2026 robot's. */
  public static MechanismModel turretModel() {
    return new ArmModel(
        kMotor,
        kTurretRatio,
        KilogramSquareMeters.of(0.05),
        kTurretMinAngle,
        kTurretMaxAngle,
        kTurretHomeAngle);
  }

  // MARK: - Hood

  private static final double kHoodRotorToSensorRatio = 14.0;
  private static final double kHoodSensorToMechanismRatio = 19.0;

  public static final Angle kHoodMinAngle = Degrees.of(0);
  public static final Angle kHoodMaxAngle = Degrees.of(40);

  public static final Angle kHoodTolerance = Degrees.of(1.3);

  /**
   * Zero is the hood's lower stop.
   *
   * <p>There is no configuration for its CANcoder, because the 2026 robot never had one: whichever way
   * round it counts was set on the sensor itself. It turns a little over twice from one end of the
   * hood's travel to the other, so the hood has to be near its lower stop when the robot is switched on.
   */
  public static TalonFXConfiguration hoodConfig() {
    var config = config(
        kHoodRotorToSensorRatio, kHoodSensorToMechanismRatio, NeutralModeValue.Brake, Amps.of(40));
    config.ClosedLoopRamps.withTorqueClosedLoopRampPeriod(Seconds.of(0.05));
    config.Slot0.withKP(18000).withKD(400)
        .withGravityType(GravityTypeValue.Arm_Cosine)
        // From horizontal to the hood's centre of mass, when the hood is at zero.
        .withGravityArmPositionOffset(Degrees.of(11))
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
    limitTravel(config, kHoodMinAngle, kHoodMaxAngle);
    return config;
  }

  /** Only for simulation. Nearly all of its inertia is its motor's rotor, through this much gearing. */
  public static MechanismModel hoodModel() {
    double ratio = kHoodRotorToSensorRatio * kHoodSensorToMechanismRatio;
    return new ArmModel(
        kMotor,
        ratio,
        KilogramSquareMeters.of(0.005 + 6e-5 * ratio * ratio),
        kHoodMinAngle,
        kHoodMaxAngle,
        kHoodMinAngle);
  }

  // MARK: - Flywheel

  private static final double kFlywheelRatio = 1.0;

  public static final AngularVelocity kFlywheelTolerance = RPM.of(30);

  /** For both motors. The follower faces the leader across the wheel, so it turns the other way. */
  public static TalonFXConfiguration flywheelConfig() {
    var config = config(kFlywheelRatio, NeutralModeValue.Coast, Amps.of(120));
    config.Slot0.withKS(11.75).withKV(0.2).withKP(10);
    return config;
  }

  /** Only for simulation, with both motors. Its inertia is an estimate from the 2026 robot's. */
  public static MechanismModel flywheelModel() {
    return new FlywheelModel(DCMotor.getKrakenX60Foc(2), kFlywheelRatio, KilogramSquareMeters.of(0.004));
  }

  // MARK: - Feeder

  private static final double kFeederRatio = 2.0;

  public static final AngularVelocity kFeederForwardSpeed = RPM.of(2500);
  public static final AngularVelocity kFeederReverseSpeed = RPM.of(-2500);

  /** For both motors, which are mounted the same way round. */
  public static TalonFXConfiguration feederConfig() {
    var config = config(kFeederRatio, NeutralModeValue.Coast, Amps.of(120));
    config.CurrentLimits.withSupplyCurrentLimit(Amps.of(40)).withSupplyCurrentLimitEnable(true);
    config.Slot0.withKS(4.7).withKV(0.06).withKP(10);
    return config;
  }

  /** Only for simulation, with both motors. Its inertia is an estimate from the 2026 robot's. */
  public static MechanismModel feederModel() {
    return new FlywheelModel(DCMotor.getKrakenX60Foc(2), kFeederRatio, KilogramSquareMeters.of(0.001));
  }

  // MARK: - Indexer

  private static final double kIndexerRatio = 20.0 / 14.0;

  public static final AngularVelocity kIndexerForwardSpeed = freeSpeed(Volts.of(8), kIndexerRatio);
  public static final AngularVelocity kIndexerReverseSpeed = freeSpeed(Volts.of(-3), kIndexerRatio);

  public static TalonFXConfiguration indexerConfig() {
    var config = config(kIndexerRatio, NeutralModeValue.Coast, Amps.of(60));
    config.MotorOutput.withInverted(InvertedValue.Clockwise_Positive);
    config.CurrentLimits.withSupplyCurrentLimit(Amps.of(10)).withSupplyCurrentLimitEnable(true);
    config.Slot0.withKP(ampsPerRotationPerSecond(kIndexerRatio));
    return config;
  }

  /** Only for simulation. Its inertia is an estimate from the 2026 robot's. */
  public static MechanismModel indexerModel() {
    return new FlywheelModel(kMotor, kIndexerRatio, KilogramSquareMeters.of(0.001));
  }

  // MARK: - Intake

  private static final double kIntakePivotRotorToSensorRatio = (50.0 / 12.0) * (60.0 / 20.0);
  private static final double kIntakePivotSensorToMechanismRatio = 48.0 / 16.0;

  public static final Angle kIntakePivotMinAngle = Degrees.of(0);
  public static final Angle kIntakePivotMaxAngle = Degrees.of(70);

  /** Zero is fully deployed, against the lower stop, with the arm level. */
  public static TalonFXConfiguration intakePivotConfig() {
    var config = config(
        kIntakePivotRotorToSensorRatio,
        kIntakePivotSensorToMechanismRatio,
        NeutralModeValue.Brake,
        Amps.of(50));
    config.MotorOutput.withInverted(InvertedValue.Clockwise_Positive);
    // 70 V per rotation and 0.5 V against gravity. A motor on a voltage also resists being turned, which
    // one on a current does not, so that part has to be asked for as kD.
    config.Slot0
        .withKP(amps(Volts.of(70)))
        .withKD(ampsPerRotationPerSecond(
            kIntakePivotRotorToSensorRatio * kIntakePivotSensorToMechanismRatio))
        .withKG(amps(Volts.of(0.5)))
        .withGravityType(GravityTypeValue.Arm_Cosine);
    config.MotionMagic
        .withMotionMagicCruiseVelocity(DegreesPerSecond.of(540))
        .withMotionMagicAcceleration(DegreesPerSecondPerSecond.of(1200))
        .withMotionMagicJerk(10);
    limitTravel(config, kIntakePivotMinAngle, kIntakePivotMaxAngle);
    return config;
  }

  /** Only for simulation, as a guess at a 3 kg arm, 0.4 m long. */
  public static MechanismModel intakePivotModel() {
    return new ArmModel(
        kMotor,
        kIntakePivotRotorToSensorRatio * kIntakePivotSensorToMechanismRatio,
        KilogramSquareMeters.of(3 * 0.4 * 0.4 / 3),
        kIntakePivotMinAngle,
        kIntakePivotMaxAngle,
        kIntakePivotMinAngle);
  }

  /**
   * The CANcoder goes a little over half way round for the pivot's whole travel, so the pivot can be
   * anywhere when the robot is switched on.
   */
  public static CANcoderConfiguration intakePivotEncoderConfig() {
    var config = new CANcoderConfiguration();
    config.MagnetSensor
        .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)
        .withAbsoluteSensorDiscontinuityPoint(Degrees.of(350).in(Rotations))
        .withMagnetOffset(Rotations.of(0.1461));
    return config;
  }

  private static final double kIntakeRollersRatio = 1.0;

  public static final AngularVelocity kIntakeRollersInSpeed = freeSpeed(Volts.of(7), kIntakeRollersRatio);
  public static final AngularVelocity kIntakeRollersOutSpeed = freeSpeed(Volts.of(-3), kIntakeRollersRatio);

  /** While the intake is folded up, to keep hold of what is in it. */
  public static final AngularVelocity kIntakeRollersStowedSpeed = freeSpeed(Volts.of(4), kIntakeRollersRatio);

  /**
   * How long the rollers would take to get from rest to all the speed 12 V could give them, so that they
   * do not pull hard every time they start or turn round. Stopping them is still immediate.
   */
  public static final Time kIntakeRollersRampTime = Seconds.of(2);

  public static TalonFXConfiguration intakeRollersConfig() {
    var config = config(kIntakeRollersRatio, NeutralModeValue.Coast, Amps.of(90));
    config.CurrentLimits.withSupplyCurrentLimit(Amps.of(30)).withSupplyCurrentLimitEnable(true);
    config.Slot0.withKP(ampsPerRotationPerSecond(kIntakeRollersRatio));
    config.MotionMagic.withMotionMagicAcceleration(
        freeSpeed(Volts.of(12), kIntakeRollersRatio).div(kIntakeRollersRampTime));
    return config;
  }

  /** Only for simulation. Its inertia is an estimate from the 2026 robot's. */
  public static MechanismModel intakeRollersModel() {
    return new FlywheelModel(kMotor, kIntakeRollersRatio, KilogramSquareMeters.of(0.001));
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

  /** For a motor that reads a CANcoder part way along the gearing, given either side of it. */
  private static TalonFXConfiguration config(
      double rotorToSensorRatio,
      double sensorToMechanismRatio,
      NeutralModeValue neutralMode,
      Current currentLimit) {
    var config = config(sensorToMechanismRatio, neutralMode, currentLimit);
    config.Feedback.withRotorToSensorRatio(rotorToSensorRatio);
    return config;
  }

  /** Both angles are measured from the mechanism's own zero. */
  private static void limitTravel(TalonFXConfiguration config, Angle min, Angle max) {
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(min).withReverseSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(max).withForwardSoftLimitEnable(true);
  }
}
