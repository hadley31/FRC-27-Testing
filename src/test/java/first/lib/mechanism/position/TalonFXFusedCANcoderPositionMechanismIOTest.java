package first.lib.mechanism.position;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.InchesPerSecond;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.measure.Distance;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.unmanaged.Unmanaged;

import first.lib.mechanism.Gains;

/**
 * Covers the zero and the conversion between rotations and distances, against a simulated TalonFX and
 * CANcoder.
 *
 * <p>The zero is what matters most. It is stored in a sensor that only knows its place within one
 * rotation, for a mechanism that may be several from where it was switched on.
 */
class TalonFXFusedCANcoderPositionMechanismIOTest {
  private static final CANBus kBus = new CANBus("sim");

  /** Ids nothing else in the test suite claims. */
  private static final int kMotorId = 58;
  private static final int kEncoderId = 59;

  /** Different from each other, so that using one for the other cannot go unnoticed. */
  private static final double kRotorToSensorRatio = 5.0;
  private static final double kSensorToMechanismRatio = 2.0;

  private static final Distance kTravelPerRotation = Inches.of(5.5);

  /** The CANcoder keeps its offset to 1/4096 of a rotation, which is under a hundredth of an inch. */
  private static final double kToleranceInches = 0.01;
  private static final double kToleranceRotations = 0.001;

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
  void startAtTheBottom() {
    moveTo(Inches.of(0));
    s_encoder.getConfigurator().apply(new CANcoderConfiguration());
    s_encoder.setPosition(0);
  }

  @AfterEach
  void disable() {
    setEnabled(false);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  /** Puts the simulated motor and CANcoder where they are with the mechanism this far up. */
  private static void moveTo(Distance height) {
    double sensorRotations = height.in(Inches) / kTravelPerRotation.in(Inches) * kSensorToMechanismRatio;
    s_encoder.getSimState().setRawPosition(sensorRotations);
    s_motor.getSimState().setRawRotorPosition(sensorRotations * kRotorToSensorRatio);
  }

  private static void moveAt(double inchesPerSecond) {
    double sensorRotations = inchesPerSecond / kTravelPerRotation.in(Inches) * kSensorToMechanismRatio;
    s_encoder.getSimState().setVelocity(sensorRotations);
    s_motor.getSimState().setRotorVelocity(sensorRotations * kRotorToSensorRatio);
  }

  /** From the bottom to ten rotations up, which is 55 inches. */
  private static TalonFXConfiguration config() {
    var config = new TalonFXConfiguration();
    config.Feedback
        .withRotorToSensorRatio(kRotorToSensorRatio)
        .withSensorToMechanismRatio(kSensorToMechanismRatio);
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(0).withReverseSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(10).withForwardSoftLimitEnable(true);
    config.Slot0.withKS(1).withKV(2).withKA(3).withKG(4).withKP(5).withKI(6).withKD(7);
    return config;
  }

  private static TalonFXFusedCANcoderPositionMechanismIO newIO() {
    return new TalonFXFusedCANcoderPositionMechanismIO(
        kMotorId, kEncoderId, kBus, kTravelPerRotation, config(), new CANcoderConfiguration());
  }

  /** Waits for the motor's reading to catch up with where the simulation put it. */
  private static void assertReads(TalonFXFusedCANcoderPositionMechanismIO io, Distance expected)
      throws InterruptedException {
    var inputs = new PositionMechanismInputsAutoLogged();
    for (int i = 0; i < 100; i++) {
      io.updateInputs(inputs);
      if (inputs.currentPosition.isNear(expected, Inches.of(kToleranceInches))) {
        break;
      }
      Thread.sleep(10);
    }
    assertEquals(expected.in(Inches), inputs.currentPosition.in(Inches), kToleranceInches);
  }

  private static double magnetOffsetOnTheDevice() {
    var magnet = new MagnetSensorConfigs();
    s_encoder.getConfigurator().refresh(magnet);
    return magnet.MagnetOffset;
  }

  @Test
  void thePositionIsHowFarTheRotationsCarryIt() throws InterruptedException {
    var io = newIO();
    moveTo(Inches.of(22));
    assertReads(io, Inches.of(22));
  }

  @Test
  void theVelocityIsHowFastTheRotationsCarryIt() throws InterruptedException {
    var io = newIO();
    var inputs = new PositionMechanismInputsAutoLogged();

    moveAt(11);
    for (int i = 0; i < 100 && inputs.currentVelocity.in(InchesPerSecond) < 10.9; i++) {
      Thread.sleep(10);
      io.updateInputs(inputs);
    }
    moveAt(0);

    assertEquals(11, inputs.currentVelocity.in(InchesPerSecond), 0.1);
  }

  @Test
  void theTargetReachesTheMotorInRotationsOfTheOutput() throws InterruptedException {
    var io = newIO();
    setEnabled(true);

    var reference = s_motor.getClosedLoopReference();
    for (int i = 0; i < 100 && Math.abs(reference.getValue() - 3) > kToleranceRotations; i++) {
      Unmanaged.feedEnable(100);
      io.setTargetPosition(Inches.of(16.5));
      Thread.sleep(10);
      reference.refresh();
    }

    assertEquals(3, reference.getValue(), kToleranceRotations);
  }

  @Test
  void theCANcoderIsConfiguredWithoutLosingItsZero() throws InterruptedException {
    newIO().setZeroOffset(Inches.of(0.55));

    var encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.withAbsoluteSensorDiscontinuityPoint(0.9);
    var io = new TalonFXFusedCANcoderPositionMechanismIO(
        kMotorId, kEncoderId, kBus, kTravelPerRotation, config(), encoderConfig);

    var magnet = new MagnetSensorConfigs();
    s_encoder.getConfigurator().refresh(magnet);
    assertEquals(0.9, magnet.AbsoluteSensorDiscontinuityPoint, kToleranceRotations);
    assertEquals(-0.2, magnet.MagnetOffset, kToleranceRotations);
    assertEquals(0.55, io.getConfiguredZeroOffset().in(Inches), kToleranceInches);
    assertReads(io, Inches.of(-0.55));
  }

  @Test
  void aStoredOffsetIsTakenOffInsideTheSensor() throws InterruptedException {
    var io = newIO();

    // 2.75 inches to a rotation of the CANcoder, so this is a fifth of one.
    io.setZeroOffset(Inches.of(0.55));

    assertEquals(-0.2, magnetOffsetOnTheDevice(), kToleranceRotations);
    assertReads(io, Inches.of(-0.55));
  }

  @Test
  void zeroingWorksHoweverManyTurnsUpItIs() throws InterruptedException {
    var io = newIO();

    // 3.2 rotations of the CANcoder, of which its offset can only take off the 0.2.
    moveTo(Inches.of(8.8));
    assertReads(io, Inches.of(8.8));

    assertEquals(0.55, io.zero().in(Inches), kToleranceInches);

    assertReads(io, Inches.of(0));
    // And it is what the sensor would come back up at after losing power here.
    assertEquals(0, s_encoder.getAbsolutePosition().getValueAsDouble(), kToleranceRotations);

    moveTo(Inches.of(19.8));
    assertReads(io, Inches.of(11));
  }

  @Test
  void aMechanismThatCannotReachZeroIsZeroedAtItsHome() throws InterruptedException {
    var io = newIO();
    moveTo(Inches.of(8.8));
    assertReads(io, Inches.of(8.8));

    // Reading 8.8 where it should read 1.1 is 7.7 too much, which is 2.8 rotations of the CANcoder. The
    // nearest place on the magnet is 0.2 the other way.
    var offset = io.zero(Inches.of(1.1));
    assertEquals(-0.55, offset.in(Inches), kToleranceInches);

    assertReads(io, Inches.of(1.1));
    // And 0.4 of a rotation is what the sensor would come back up at after losing power here.
    assertEquals(0.4, s_encoder.getAbsolutePosition().getValueAsDouble(), kToleranceRotations);

    var restarted = newIO();
    restarted.setZeroOffset(offset);
    Thread.sleep(100);
    assertReads(restarted, Inches.of(1.1));
  }

  @Test
  void restartingTheCodeDoesNotMoveTheZero() throws InterruptedException {
    var io = newIO();
    moveTo(Inches.of(8.8));
    assertReads(io, Inches.of(8.8));
    var offset = io.zero();
    moveTo(Inches.of(19.8));
    assertReads(io, Inches.of(11));

    // What a mechanism does with its stored offset when it is built.
    var restarted = newIO();
    restarted.setZeroOffset(offset);
    Thread.sleep(100);

    assertReads(restarted, Inches.of(11));
  }

  @Test
  void theTravelLimitsStayWhereTheyWereDeclared() throws InterruptedException {
    var io = newIO();
    moveTo(Inches.of(8.8));
    assertReads(io, Inches.of(8.8));
    io.zero();

    // The motor compares them with a position that is already zeroed.
    var config = new TalonFXConfiguration();
    s_motor.getConfigurator().refresh(config);
    assertEquals(0, config.SoftwareLimitSwitch.ReverseSoftLimitThreshold, kToleranceRotations);
    assertEquals(10, config.SoftwareLimitSwitch.ForwardSoftLimitThreshold, kToleranceRotations);
  }

  @Test
  void tuningChangesTheMotorButNotTheConfiguredGains() {
    var io = newIO();
    io.setGains(new Gains(0, 0, 0, 2.5, 50, 0, 0));

    var config = new TalonFXConfiguration();
    s_motor.getConfigurator().refresh(config);
    assertEquals(50, config.Slot0.kP, 1e-6);
    assertEquals(2.5, config.Slot0.kG, 1e-6);
    assertEquals(new Gains(1, 2, 3, 4, 5, 6, 7), io.getConfiguredGains());
  }
}
