package first.lib.mechanism.angle;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import first.lib.mechanism.Gains;

/**
 * Covers the two sign conversions in this IO, against a simulated CANcoder.
 *
 * <p>They are the whole risk in the class: {@code MagnetOffset} is <em>added</em> to what the sensor
 * reports while {@link first.lib.mechanism.ZeroableMechanismIO}'s offset is taken away from it, and
 * the two are also in different rotations. Get either backwards and a zeroed mechanism runs to twice
 * its error in the wrong direction, which is not something to find out on a field.
 */
class TalonFXFusedCANcoderAngleMechanismIOTest {
  private static final CANBus kBus = new CANBus("sim");

  /** Ids nothing else in the test suite claims. */
  private static final int kMotorId = 40;
  private static final int kEncoderId = 41;

  /**
   * The CANcoder quantizes {@code MagnetOffset} to 1/4096 of a rotation, so a value written here
   * comes back rounded. Asserting to one count is asserting everything the device can actually hold.
   */
  private static final double kMagnetOffsetResolution = 1.0 / 4096.0;

  private static final double kRotorToSensorRatio = 25.0;

  /** The motor reports its angle in steps of 1/4096 of a rotation, which is just under this. */
  private static final double kReadingToleranceDegrees = 0.1;

  private static TalonFX s_motor;
  private static CANcoder s_encoder;

  /** Separate handles, so that assertions go to the devices and not to the IO's copies. */
  @BeforeAll
  static void openDevices() {
    // Phoenix needs the HAL up before it will bring its simulated CAN bus up.
    HAL.initialize();
    s_motor = new TalonFX(kMotorId, kBus);
    s_encoder = new CANcoder(kEncoderId, kBus);
  }

  @AfterAll
  static void closeDevices() {
    s_motor.close();
    s_encoder.close();
  }

  /** The tests share one sensor, and both its offset and its count of turns outlive an IO. */
  @BeforeEach
  void startFresh() {
    turnTo(Rotations.of(0));
    s_encoder.getConfigurator().apply(new CANcoderConfiguration());
    s_encoder.setPosition(0);
  }

  /** With limits further out than any of these goes, since there have to be some. */
  private static TalonFXConfiguration geared(double sensorToMechanismRatio) {
    var config = new TalonFXConfiguration();
    config.Feedback
        .withRotorToSensorRatio(kRotorToSensorRatio)
        .withSensorToMechanismRatio(sensorToMechanismRatio);
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(-100).withReverseSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(100).withForwardSoftLimitEnable(true);
    return config;
  }

  private static TalonFXFusedCANcoderAngleMechanismIO ioWith(TalonFXConfiguration motorConfig) {
    return new TalonFXFusedCANcoderAngleMechanismIO(
        kMotorId, kEncoderId, kBus, motorConfig, new CANcoderConfiguration());
  }

  private static TalonFXConfiguration motorConfigOnTheDevice() {
    var config = new TalonFXConfiguration();
    s_motor.getConfigurator().refresh(config);
    return config;
  }

  /** Turns the simulated motor and CANcoder, for a CANcoder on the mechanism itself. */
  private static void turnTo(Angle angle) {
    s_encoder.getSimState().setRawPosition(angle.in(Rotations));
    s_motor.getSimState().setRawRotorPosition(angle.in(Rotations) * kRotorToSensorRatio);
  }

  /** Waits for the motor's reading to catch up with where the simulation put it. */
  private static void assertReads(TalonFXFusedCANcoderAngleMechanismIO io, Angle expected)
      throws InterruptedException {
    var inputs = new AngleMechanismInputsAutoLogged();
    for (int i = 0; i < 100; i++) {
      io.updateInputs(inputs);
      if (inputs.currentAngle.isNear(expected, Degrees.of(kReadingToleranceDegrees))) {
        break;
      }
      Thread.sleep(10);
    }
    assertEquals(expected.in(Degrees), inputs.currentAngle.in(Degrees), kReadingToleranceDegrees);
  }

  @Test
  void aStoredOffsetIsWrittenToTheMagnetWithTheSignTheSensorExpects() {
    var io = ioWith(geared(1.0));

    io.setZeroOffset(Degrees.of(10));

    // Negative: the mechanism reads 10 degrees high, so the sensor has to report 10 degrees less.
    assertEquals(
        Degrees.of(-10).in(Rotations),
        magnetOffsetOnTheDevice(),
        kMagnetOffsetResolution,
        "a positive offset should trim the magnet in the negative direction");
  }

  @Test
  void theRatioScalesTheOffsetIntoTheSensorsOwnRotations() {
    var io = ioWith(geared(2.0));

    // Two sensor rotations per mechanism rotation, so a mechanism angle is twice as many sensor
    // rotations -- the conversion MagnetOffset is written in.
    io.setZeroOffset(Degrees.of(10));

    assertEquals(
        Degrees.of(-20).in(Rotations),
        magnetOffsetOnTheDevice(),
        kMagnetOffsetResolution,
        "the offset should be scaled by sensorToMechanismRatio");
  }

  @Test
  void zeroingAMechanismAlreadyReadingZeroLeavesTheOffsetWhereItIs() throws InterruptedException {
    var io = ioWith(geared(1.0));

    io.setZeroOffset(Degrees.of(10));

    turnTo(Degrees.of(10));
    assertReads(io, Degrees.of(0));

    // The simulated mechanism sits at zero, so there is nothing to correct and zero() must be a
    // fixed point. That makes this a test of both conversions at once: it only comes back as 10 if
    // the offset written out and the offset read back use opposite signs and the same ratio.
    var offset = io.zero();

    assertEquals(
        10.0,
        offset.in(Degrees),
        kReadingToleranceDegrees,
        "zeroing a mechanism that already reads zero should not move the frame");
  }

  @Test
  void aNegativeOffsetTrimsTheOtherWay() {
    var io = ioWith(geared(1.0));

    io.setZeroOffset(Degrees.of(-7.5));

    assertTrue(
        magnetOffsetOnTheDevice() > 0.0,
        "a negative offset should trim the magnet in the positive direction");
    assertEquals(
        Degrees.of(7.5).in(Rotations), magnetOffsetOnTheDevice(), kMagnetOffsetResolution);
  }

  @Test
  void zeroingWorksWhenTheOffsetGoesPastARotation() throws InterruptedException {
    var io = ioWith(geared(1.0));
    io.setZeroOffset(Rotations.of(0.4));
    turnTo(Rotations.of(1.1));
    assertReads(io, Rotations.of(0.7));

    // 1.1 rotations altogether, which is more than the magnet offset reaches.
    var offset = io.zero();

    assertEquals(0.1, offset.in(Rotations), kMagnetOffsetResolution);
    assertReads(io, Rotations.of(0));
    turnTo(Rotations.of(1.35));
    assertReads(io, Rotations.of(0.25));
  }

  @Test
  void aMechanismThatCannotReachZeroIsZeroedAtItsHome() throws InterruptedException {
    var io = ioWith(geared(1.0));
    turnTo(Degrees.of(45));
    assertReads(io, Degrees.of(45));

    var offset = io.zero(Degrees.of(10));

    assertEquals(35.0, offset.in(Degrees), kReadingToleranceDegrees);
    assertReads(io, Degrees.of(10));
    // And it is what the sensor would come back up at after losing power here.
    assertEquals(
        10.0,
        s_encoder.getAbsolutePosition().getValue().in(Degrees),
        kReadingToleranceDegrees);

    var restarted = ioWith(geared(1.0));
    restarted.setZeroOffset(offset);
    Thread.sleep(100);
    assertReads(restarted, Degrees.of(10));
  }

  @Test
  void theMotorIsConfiguredAsAskedButReadsTheCANcoder() {
    var config = geared(2.0);
    config.CurrentLimits.withStatorCurrentLimit(70);
    config.SoftwareLimitSwitch.withForwardSoftLimitThreshold(Degrees.of(90));
    ioWith(config);

    var onTheDevice = motorConfigOnTheDevice();
    assertEquals(70, onTheDevice.CurrentLimits.StatorCurrentLimit, 1e-6);
    assertEquals(0.25, onTheDevice.SoftwareLimitSwitch.ForwardSoftLimitThreshold, 1e-3);
    assertEquals(kRotorToSensorRatio, onTheDevice.Feedback.RotorToSensorRatio, 1e-6);
    assertEquals(2.0, onTheDevice.Feedback.SensorToMechanismRatio, 1e-6);
    assertEquals(
        FeedbackSensorSourceValue.FusedCANcoder, onTheDevice.Feedback.FeedbackSensorSource);
    assertEquals(kEncoderId, onTheDevice.Feedback.FeedbackRemoteSensorID);

    // The caller's own is left alone, in case it describes another motor as well.
    assertEquals(FeedbackSensorSourceValue.RotorSensor, config.Feedback.FeedbackSensorSource);
  }

  @Test
  void theCANcoderIsConfiguredWithoutLosingItsZero() {
    ioWith(geared(1.0)).setZeroOffset(Degrees.of(10));

    // No offset among these, so the code has nothing better to offer than the one already there.
    var encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor
        .withSensorDirection(SensorDirectionValue.Clockwise_Positive)
        .withAbsoluteSensorDiscontinuityPoint(0.7);
    var io = new TalonFXFusedCANcoderAngleMechanismIO(
        kMotorId, kEncoderId, kBus, geared(1.0), encoderConfig);
    assertEquals(10.0, io.getConfiguredZeroOffset().in(Degrees), kReadingToleranceDegrees);

    var magnet = magnetConfigOnTheDevice();
    assertEquals(SensorDirectionValue.Clockwise_Positive, magnet.SensorDirection);
    assertEquals(0.7, magnet.AbsoluteSensorDiscontinuityPoint, kMagnetOffsetResolution);
    assertEquals(Degrees.of(-10).in(Rotations), magnet.MagnetOffset, kMagnetOffsetResolution);

    // And the rest of it is still there once a zero has been written.
    io.setZeroOffset(Degrees.of(20));
    magnet = magnetConfigOnTheDevice();
    assertEquals(SensorDirectionValue.Clockwise_Positive, magnet.SensorDirection);
    assertEquals(0.7, magnet.AbsoluteSensorDiscontinuityPoint, kMagnetOffsetResolution);
    assertEquals(Degrees.of(-20).in(Rotations), magnet.MagnetOffset, kMagnetOffsetResolution);
  }

  @Test
  void aCANcoderNobodyDescribedIsLeftAsItIs() {
    var tuner = new CANcoderConfiguration();
    tuner.MagnetSensor
        .withSensorDirection(SensorDirectionValue.Clockwise_Positive)
        .withAbsoluteSensorDiscontinuityPoint(0.7)
        .withMagnetOffset(0.3);
    s_encoder.getConfigurator().apply(tuner);
    double before = magnetOffsetOnTheDevice();

    var io = new TalonFXFusedCANcoderAngleMechanismIO(
        kMotorId, kEncoderId, kBus, geared(1.0));
    io.setZeroOffset(io.getConfiguredZeroOffset());

    var magnet = magnetConfigOnTheDevice();
    assertEquals(SensorDirectionValue.Clockwise_Positive, magnet.SensorDirection);
    assertEquals(0.7, magnet.AbsoluteSensorDiscontinuityPoint, kMagnetOffsetResolution);
    assertEquals(before, magnet.MagnetOffset, 1e-9);
  }

  @Test
  void anOffsetInTheConfigurationIsTheZeroToStartFrom() {
    ioWith(geared(3.0)).setZeroOffset(Degrees.of(10));

    var encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.withMagnetOffset(0.15);
    var io = new TalonFXFusedCANcoderAngleMechanismIO(
        kMotorId, kEncoderId, kBus, geared(3.0), encoderConfig);

    assertEquals(0.15, magnetOffsetOnTheDevice(), kMagnetOffsetResolution);
    // Added to what the CANcoder reads, so it is taken away as an offset. And three times smaller,
    // because the CANcoder turns three times for each turn of the mechanism.
    assertEquals(-0.05, io.getConfiguredZeroOffset().in(Rotations), kMagnetOffsetResolution);

    // What a mechanism does with it at every boot, which has to leave the CANcoder as it was.
    double kept = magnetOffsetOnTheDevice();
    for (int boot = 0; boot < 3; boot++) {
      var restarted = ioWith(geared(3.0));
      restarted.setZeroOffset(restarted.getConfiguredZeroOffset());
    }
    assertEquals(kept, magnetOffsetOnTheDevice(), 1e-9);
  }

  @Test
  void tuningTheGainsDoesNotForgetHowGravityActs() {
    var config = geared(1.0);
    config.Slot0.withGravityType(GravityTypeValue.Arm_Cosine).withKG(4).withKP(5);
    var io = ioWith(config);

    io.setGains(new Gains(0, 0, 0, 2.5, 60, 0, 0));

    var slot = motorConfigOnTheDevice().Slot0;
    assertEquals(60, slot.kP, 1e-6);
    assertEquals(2.5, slot.kG, 1e-6);
    assertEquals(GravityTypeValue.Arm_Cosine, slot.GravityType);
    // What the code says they are, whatever has been tuned.
    assertEquals(new Gains(0, 0, 0, 4, 5, 0, 0), io.getConfiguredGains());
  }

  /** As the device holds it, rather than anything the IO kept. */
  private static MagnetSensorConfigs magnetConfigOnTheDevice() {
    var magnet = new MagnetSensorConfigs();
    s_encoder.getConfigurator().refresh(magnet);
    return magnet;
  }

  private static double magnetOffsetOnTheDevice() {
    return magnetConfigOnTheDevice().MagnetOffset;
  }
}
