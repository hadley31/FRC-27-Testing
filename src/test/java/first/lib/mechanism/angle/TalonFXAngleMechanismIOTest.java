package first.lib.mechanism.angle;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.wpilib.units.Units.Degrees;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;

import first.lib.mechanism.Gains;

/**
 * Covers what this IO tells the motor, against a simulated TalonFX.
 *
 * <p>The travel limits are what matter most. The zero is kept in software and the limits are enforced
 * in the motor, so a limit that does not follow the zero lets the mechanism drive into its hard stop
 * while everything on the dashboard reads as it should.
 */
class TalonFXAngleMechanismIOTest {
  private static final CANBus kBus = new CANBus("sim");

  /** An id nothing else in the test suite claims. */
  private static final int kMotorId = 42;

  private static final double kGearRatio = 10.0;

  /** Finer than the resolution the device keeps an angle at. */
  private static final double kToleranceDegrees = 0.05;

  @BeforeAll
  static void initHal() {
    // Phoenix needs the HAL up before it will bring its simulated CAN bus up.
    HAL.initialize();
  }

  private static TalonFXConfiguration limitedTo(Angle min, Angle max) {
    var config = new TalonFXConfiguration();
    config.Feedback.withSensorToMechanismRatio(kGearRatio);
    config.Slot0.withGravityType(GravityTypeValue.Arm_Cosine);
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(min).withReverseSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(max).withForwardSoftLimitEnable(true);
    return config;
  }

  private static void assertLimits(double min, double max) {
    var limits = configOnTheDevice().SoftwareLimitSwitch;
    assertEquals(min, limits.getReverseSoftLimitThresholdMeasure().in(Degrees), kToleranceDegrees);
    assertEquals(max, limits.getForwardSoftLimitThresholdMeasure().in(Degrees), kToleranceDegrees);
  }

  @Test
  void theMotorIsConfiguredBeforeAnythingCanMoveIt() {
    new TalonFXAngleMechanismIO(kMotorId, kBus, limitedTo(Degrees.of(-90), Degrees.of(270)));

    assertEquals(kGearRatio, configOnTheDevice().Feedback.SensorToMechanismRatio, 1e-6);
    assertLimits(-90, 270);
  }

  @Test
  void theTravelLimitsFollowTheZero() {
    var io = new TalonFXAngleMechanismIO(
        kMotorId, kBus, limitedTo(Degrees.of(-90), Degrees.of(270)));

    // The motor reads 30 where the mechanism is at zero, so it reads 300 at the 270 degree limit.
    io.setZeroOffset(Degrees.of(30));
    assertLimits(-60, 300);

    // From where they were declared, not from where the last zero left them.
    io.setZeroOffset(Degrees.of(-10));
    assertLimits(-100, 260);
  }

  @Test
  void theZeroButtonMovesTheLimitsToo() {
    var io = new TalonFXAngleMechanismIO(kMotorId, kBus, limitedTo(Degrees.of(0), Degrees.of(40)));
    io.setZeroOffset(Degrees.of(30));

    // The simulated motor sits at zero, so that is what gets taken as the new one.
    Angle offset = io.zero();

    assertEquals(0.0, offset.in(Degrees), kToleranceDegrees);
    assertLimits(0, 40);
  }

  @Test
  void aMechanismWithoutTravelLimitsIsNotGivenAny() {
    var io = new TalonFXAngleMechanismIO(kMotorId, kBus, new TalonFXConfiguration());
    io.setZeroOffset(Degrees.of(30));

    var limits = configOnTheDevice().SoftwareLimitSwitch;
    assertFalse(limits.ForwardSoftLimitEnable);
    assertFalse(limits.ReverseSoftLimitEnable);
  }

  @Test
  void theConfiguredGainsAreTheOnesInTheCodeWhateverHasBeenTuned() {
    var config = new TalonFXConfiguration();
    config.Slot0.withKS(1).withKV(2).withKA(3).withKG(4).withKP(5).withKI(6).withKD(7);
    var io = new TalonFXAngleMechanismIO(kMotorId, kBus, config);

    io.setGains(new Gains(0, 0, 0, 0, 50, 0, 0));

    assertEquals(new Gains(1, 2, 3, 4, 5, 6, 7), io.getConfiguredGains());
  }

  @Test
  void tuningTheGainsDoesNotForgetHowGravityActs() {
    var io = new TalonFXAngleMechanismIO(kMotorId, kBus, limitedTo(Degrees.of(0), Degrees.of(40)));
    io.setGains(new Gains(0, 0, 0, 2.5, 60, 0, 0));

    var slot = configOnTheDevice().Slot0;
    assertEquals(60, slot.kP, 1e-6);
    assertEquals(2.5, slot.kG, 1e-6);
    assertEquals(GravityTypeValue.Arm_Cosine, slot.GravityType);
  }

  /** Read through a separate handle, so the assertion goes to the device and not to the IO's copy. */
  private static TalonFXConfiguration configOnTheDevice() {
    var config = new TalonFXConfiguration();
    new TalonFX(kMotorId, kBus).getConfigurator().refresh(config);
    return config;
  }
}
