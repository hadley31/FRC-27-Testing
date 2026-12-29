package first.robot.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import first.robot.util.Constants.DriveConstants;

/**
 * Holds {@link MechanismConstants} to the G3-2026 robot's own code ({@code event-grits}), whose numbers are
 * written out here as they stood there. This is the same robot, so a difference is a mistake unless
 * somebody has changed the robot, in which case the number here goes too.
 */
class Robot2026ConstantsTest {
  private static final DCMotor kKraken = DCMotor.getKrakenX60Foc(1);

  private static void assertGearing(double rotorToSensor, double sensorToMechanism, TalonFXConfiguration config) {
    assertEquals(rotorToSensor, config.Feedback.RotorToSensorRatio, 1e-9);
    assertEquals(sensorToMechanism, config.Feedback.SensorToMechanismRatio, 1e-9);
  }

  /** @param supplyAmps 0 for a motor the 2026 code gave no limit of its own */
  private static void assertCurrents(double statorAmps, double supplyAmps, TalonFXConfiguration config) {
    var limits = config.CurrentLimits;
    assertTrue(limits.StatorCurrentLimitEnable);
    assertEquals(statorAmps, limits.StatorCurrentLimit, 1e-9);
    assertEquals(statorAmps, config.TorqueCurrent.PeakForwardTorqueCurrent, 1e-9);
    assertEquals(-statorAmps, config.TorqueCurrent.PeakReverseTorqueCurrent, 1e-9);
    assertTrue(limits.SupplyCurrentLimitEnable);
    assertEquals(
        supplyAmps > 0 ? supplyAmps : new TalonFXConfiguration().CurrentLimits.SupplyCurrentLimit,
        limits.SupplyCurrentLimit, 1e-9);
  }

  private static void assertMotor(
      InvertedValue inverted, NeutralModeValue neutralMode, TalonFXConfiguration config) {
    assertEquals(inverted, config.MotorOutput.Inverted);
    assertEquals(neutralMode, config.MotorOutput.NeutralMode);
  }

  private static void assertTravel(double minDegrees, double maxDegrees, TalonFXConfiguration config) {
    var limits = config.SoftwareLimitSwitch;
    assertTrue(limits.ReverseSoftLimitEnable && limits.ForwardSoftLimitEnable);
    assertEquals(minDegrees / 360, limits.ReverseSoftLimitThreshold, 1e-9);
    assertEquals(maxDegrees / 360, limits.ForwardSoftLimitThreshold, 1e-9);
  }

  /** In the order the 2026 code's {@code Gains} took them. */
  private static void assertGains(
      double kP, double kI, double kD, double kS, double kV, double kA, double kG,
      TalonFXConfiguration config) {
    var slot = config.Slot0;
    assertEquals(kP, slot.kP, 1e-9);
    assertEquals(kI, slot.kI, 1e-9);
    assertEquals(kD, slot.kD, 1e-9);
    assertEquals(kS, slot.kS, 1e-9);
    assertEquals(kV, slot.kV, 1e-9);
    assertEquals(kA, slot.kA, 1e-9);
    assertEquals(kG, slot.kG, 1e-9);
  }

  @Test
  void theCanIds() {
    assertEquals(23, MechanismConstants.kIntakePivotId);
    assertEquals(24, MechanismConstants.kIntakeRollersId);
    assertEquals(25, MechanismConstants.kIntakePivotEncoderId);
    assertEquals(26, MechanismConstants.kHoodId);
    assertEquals(27, MechanismConstants.kHoodEncoderId);
    assertEquals(28, MechanismConstants.kFlywheelLeaderId);
    assertEquals(29, MechanismConstants.kFlywheelFollowerId);
    assertEquals(30, MechanismConstants.kTurretId);
    assertEquals(33, MechanismConstants.kIndexerId);
    assertEquals(34, MechanismConstants.kFeederLeaderId);
    assertEquals(36, MechanismConstants.kFeederFollowerId);
  }

  @Test
  void theFlywheel() {
    var config = MechanismConstants.flywheelConfig();
    assertGearing(1, 1, config);
    assertMotor(InvertedValue.CounterClockwise_Positive, NeutralModeValue.Coast, config);
    assertCurrents(120, 0, config);
    assertGains(10, 0, 0, 11.75, 0.2, 0, 0, config);
    // Tightened from the 50 RPM the 2026 robot had.
    assertEquals(30, MechanismConstants.kFlywheelTolerance.in(RPM), 1e-9);
  }

  @Test
  void theFeeder() {
    var config = MechanismConstants.feederConfig();
    assertGearing(1, 2, config);
    assertMotor(InvertedValue.CounterClockwise_Positive, NeutralModeValue.Coast, config);
    assertCurrents(120, 40, config);
    assertGains(10, 0, 0, 4.7, 0.06, 0, 0, config);
    assertEquals(2500, MechanismConstants.kFeederForwardSpeed.in(RPM), 1e-9);
    assertEquals(-2500, MechanismConstants.kFeederReverseSpeed.in(RPM), 1e-9);
  }

  @Test
  void theHood() {
    var config = MechanismConstants.hoodConfig();
    assertGearing(14, 19, config);
    assertMotor(InvertedValue.CounterClockwise_Positive, NeutralModeValue.Brake, config);
    assertCurrents(40, 0, config);
    assertTravel(0, 40, config);
    assertGains(18000, 0, 400, 0, 0, 0, 0, config);
    assertEquals(GravityTypeValue.Arm_Cosine, config.Slot0.GravityType);
    assertEquals(11.0 / 360, config.Slot0.GravityArmPositionOffset, 1e-9);
    assertEquals(0.05, config.ClosedLoopRamps.TorqueClosedLoopRampPeriod, 1e-9);
    assertEquals(0, config.MotionMagic.MotionMagicAcceleration, "it goes straight to its target");
    // Tightened from the 2 degrees the 2026 robot had.
    assertEquals(1.3, MechanismConstants.kHoodTolerance.in(Degrees), 1e-9);
  }

  @Test
  void theTurret() {
    var config = MechanismConstants.turretConfig();
    assertGearing(1, (60.0 / 12) * (82.0 / 10), config);
    assertMotor(InvertedValue.CounterClockwise_Positive, NeutralModeValue.Brake, config);
    assertCurrents(60, 40, config);
    assertTravel(-90, 270, config);
    assertGains(7000, 0, 80, 5, 0, 0, 0, config);
    assertEquals(8, config.MotionMagic.MotionMagicCruiseVelocity, 1e-9);
    assertEquals(9, config.MotionMagic.MotionMagicAcceleration, 1e-9);
    assertEquals(0.05, config.ClosedLoopRamps.TorqueClosedLoopRampPeriod, 1e-9);
    assertEquals(90, MechanismConstants.kTurretHomeAngle.in(Degrees), 1e-9);
    assertEquals(5, MechanismConstants.kTurretTolerance.in(Degrees), 1e-9);
  }

  @Test
  void theIndexer() {
    var config = MechanismConstants.indexerConfig();
    assertGearing(1, 20.0 / 14, config);
    assertMotor(InvertedValue.Clockwise_Positive, NeutralModeValue.Coast, config);
    assertCurrents(60, 10, config);
    assertPullsLikeAVoltage(8, MechanismConstants.kIndexerForwardSpeed, config);
    assertPullsLikeAVoltage(-3, MechanismConstants.kIndexerReverseSpeed, config);
  }

  @Test
  void theIntakeRollers() {
    var config = MechanismConstants.intakeRollersConfig();
    assertGearing(1, 1, config);
    assertMotor(InvertedValue.CounterClockwise_Positive, NeutralModeValue.Coast, config);
    assertCurrents(90, 30, config);
    assertPullsLikeAVoltage(7, MechanismConstants.kIntakeRollersInSpeed, config);
    assertPullsLikeAVoltage(-3, MechanismConstants.kIntakeRollersOutSpeed, config);
    assertPullsLikeAVoltage(4, MechanismConstants.kIntakeRollersStowedSpeed, config);

    // A voltage that climbs steadily to 12 V over two seconds is a target that climbs steadily to what
    // 12 V would reach, which is where the motor stops drawing anything.
    double freeSpeedAt12Volts = 12 * kKraken.Kv / (2 * Math.PI);
    assertEquals(freeSpeedAt12Volts / 2, config.MotionMagic.MotionMagicAcceleration, 0.01);
  }

  /** Only the rollers had a ramp. */
  @Test
  void nothingElseThatSpinsRampsUp() {
    assertEquals(0, MechanismConstants.flywheelConfig().MotionMagic.MotionMagicAcceleration);
    assertEquals(0, MechanismConstants.feederConfig().MotionMagic.MotionMagicAcceleration);
    assertEquals(0, MechanismConstants.indexerConfig().MotionMagic.MotionMagicAcceleration);
  }

  /**
   * Compares the current asked for at every speed with what a motor would draw on the voltage the 2026
   * robot gave it.
   */
  private static void assertPullsLikeAVoltage(
      double volts, AngularVelocity target, TalonFXConfiguration config) {
    for (double rps = -20; rps <= 60; rps += 10) {
      double asked = config.Slot0.kP * (target.in(RotationsPerSecond) - rps);
      double rotorRadiansPerSecond = 2 * Math.PI * rps * config.Feedback.SensorToMechanismRatio;
      assertEquals(kKraken.getCurrent(rotorRadiansPerSecond, volts), asked, 0.01, rps + " rps");
    }
  }

  @Test
  void theIntakePivot() {
    var config = MechanismConstants.intakePivotConfig();
    assertGearing((50.0 / 12) * (60.0 / 20), 48.0 / 16, config);
    assertMotor(InvertedValue.Clockwise_Positive, NeutralModeValue.Brake, config);
    assertCurrents(50, 0, config);
    assertTravel(0, 70, config);
    assertEquals(GravityTypeValue.Arm_Cosine, config.Slot0.GravityType);
    assertEquals(540.0 / 360, config.MotionMagic.MotionMagicCruiseVelocity, 1e-9);
    assertEquals(1200.0 / 360, config.MotionMagic.MotionMagicAcceleration, 1e-9);
    assertEquals(10, config.MotionMagic.MotionMagicJerk, 1e-9);

    // 70 V per rotation of error, 0.5 V against gravity, and whatever the motor's own turning takes off.
    double error = 0.01;
    double rps = 0.3;
    double asked = config.Slot0.kP * error + config.Slot0.kG - config.Slot0.kD * rps;
    double rotorRadiansPerSecond = 2 * Math.PI * rps * 37.5;
    assertEquals(kKraken.getCurrent(rotorRadiansPerSecond, 70 * error + 0.5), asked, 0.01);
  }

  @Test
  void theIntakePivotsEncoder() {
    var magnet = MechanismConstants.intakePivotEncoderConfig().MagnetSensor;
    assertEquals(0.1461, magnet.MagnetOffset, 1e-9);
    assertEquals(350.0 / 360, magnet.AbsoluteSensorDiscontinuityPoint, 1e-9);
    assertEquals(SensorDirectionValue.CounterClockwise_Positive, magnet.SensorDirection);
  }

  @Test
  void howFastTheRobotDrives() {
    assertEquals(4.5, DriveConstants.kMaxLinearVelocity.in(MetersPerSecond), 1e-9);
    // The modules sit 9.125 in forward of the middle and 12.625 in to the side.
    double radiusMeters = Math.hypot(9.125, 12.625) * 0.0254;
    assertEquals(
        0.9 * 4.5 / radiusMeters, DriveConstants.kMaxAngularVelocity.in(RadiansPerSecond), 1e-6);
  }
}
