package first.lib.mechanism.angle;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;

import java.util.function.DoublePredicate;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;

import first.lib.mechanism.Gains;

/**
 * Covers what this IO tells the motor, against a simulated TalonFX.
 *
 * <p>The zero is what matters most. The motor enforces the travel limits and holds the mechanism up
 * against gravity by its own reading, so a zero it does not know about lets the mechanism drive into
 * its hard stop, or sag, while everything on the dashboard reads as it should.
 */
class TalonFXAngleMechanismIOTest {
  private static final CANBus kBus = new CANBus("sim");

  /** An id nothing else in the test suite claims. */
  private static final int kMotorId = 42;

  private static final double kGearRatio = 10.0;

  /** Finer than the resolution the device keeps an angle at. */
  private static final double kToleranceDegrees = 0.05;

  /** The motor reports its angle in steps of 1/4096 of a rotation, which is just under this. */
  private static final double kReadingToleranceDegrees = 0.1;

  private static TalonFX s_motor;

  /** A separate handle, so that assertions go to the device and not to the IO's copy. */
  @BeforeAll
  static void openMotor() {
    // Phoenix needs the HAL up before it will bring its simulated CAN bus up.
    HAL.initialize();
    s_motor = new TalonFX(kMotorId, kBus);
  }

  @AfterAll
  static void closeMotor() {
    s_motor.close();
  }

  /** The tests share one motor, whose zero outlives an IO. */
  @BeforeEach
  void startFresh() throws InterruptedException {
    turnTo(Degrees.of(0));
    s_motor.getConfigurator().apply(new TalonFXConfiguration());
    Thread.sleep(50);
    s_motor.setPosition(0);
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

  /** Turns the simulated rotor to where it is with the mechanism this far from where it started. */
  private static void turnTo(Angle angle) {
    s_motor.getSimState().setRawRotorPosition(angle.in(Rotations) * kGearRatio);
  }

  /** Waits for the motor's reading to catch up with where the simulation put it. */
  private static void assertReads(TalonFXAngleMechanismIO io, Angle expected)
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
  void zeroingTakesWhereverItIsNow() throws InterruptedException {
    var io = new TalonFXAngleMechanismIO(kMotorId, kBus, limitedTo(Degrees.of(0), Degrees.of(40)));
    turnTo(Degrees.of(90));
    assertReads(io, Degrees.of(90));

    assertEquals(0.0, io.zero().in(Degrees), kToleranceDegrees);

    assertReads(io, Degrees.of(0));
    turnTo(Degrees.of(120));
    assertReads(io, Degrees.of(30));
  }

  @Test
  void aMechanismThatCannotReachZeroIsZeroedAtItsHome() throws InterruptedException {
    var io = new TalonFXAngleMechanismIO(kMotorId, kBus, limitedTo(Degrees.of(10), Degrees.of(30)));
    turnTo(Degrees.of(90));
    assertReads(io, Degrees.of(90));

    // Zero is still where it was meant to be, so there is no offset to speak of.
    assertEquals(0.0, io.zero(Degrees.of(10)).in(Degrees), kToleranceDegrees);

    assertReads(io, Degrees.of(10));
    assertLimits(10, 30);
    turnTo(Degrees.of(90 + 20));
    assertReads(io, Degrees.of(30));
  }

  @Test
  void theMotorKeepsToItsLimitsAsMeasuredFromTheZero() throws InterruptedException {
    var io = new TalonFXAngleMechanismIO(kMotorId, kBus, limitedTo(Degrees.of(0), Degrees.of(40)));
    io.setGains(new Gains(0, 0, 0, 0, 500, 0, 0));
    turnTo(Degrees.of(90));
    assertReads(io, Degrees.of(90));
    io.zero();

    // Declared once and never moved, because the motor compares them with a reading that is zeroed.
    assertLimits(0, 40);
    setEnabled(true);

    // Told to go to 90, the motor goes for its limit instead: up from below it, and down from above.
    turnTo(Degrees.of(90 + 20));
    double below = outputWhenSentTo90(io);
    assertTrue(below > 0.3, "should be climbing towards 40 degrees, but was at " + below + " V");
    turnTo(Degrees.of(90 + 45));
    double above = outputWhenSentTo90(io);
    assertTrue(above < -0.1, "should be coming back to 40 degrees, but was at " + above + " V");
  }

  /** The voltage at the simulated motor's terminals, from wherever the mechanism is. */
  private static double outputWhenSentTo90(TalonFXAngleMechanismIO io) throws InterruptedException {
    s_motor.getSimState().setSupplyVoltage(12);
    for (int i = 0; i < 25; i++) {
      Unmanaged.feedEnable(100);
      io.setTargetAngle(Degrees.of(90));
      Thread.sleep(20);
    }
    return s_motor.getSimState().getMotorVoltage();
  }

  @Test
  void gravityIsWorkedOutFromTheZero() throws InterruptedException {
    var config = limitedTo(Degrees.of(-90), Degrees.of(90));
    config.Slot0.withKG(10);
    var io = new TalonFXAngleMechanismIO(kMotorId, kBus, config);

    // Level, with a motor that has counted a quarter turn. By its own count the arm points straight up
    // and needs no holding.
    turnTo(Degrees.of(90));
    assertReads(io, Degrees.of(90));
    io.zero();
    assertReads(io, Degrees.of(0));

    setEnabled(true);
    var feedforward = s_motor.getClosedLoopFeedForward();
    for (int i = 0; i < 100 && feedforward.getValue() < 9.9; i++) {
      Unmanaged.feedEnable(100);
      io.setTargetAngle(Degrees.of(0));
      Thread.sleep(10);
      feedforward.refresh();
    }
    assertTrue(feedforward.getValue() > 9.9, "a level arm should get all 10 A, but got " + feedforward);
  }

  /** Where the motor's controller is aiming for a moment after being sent a whole turn away. */
  private static double aimedAtSoonAfterBeingSentATurnAway(TalonFXConfiguration config)
      throws InterruptedException {
    var io = new TalonFXAngleMechanismIO(kMotorId, kBus, config);
    assertReads(io, Degrees.of(0));

    setEnabled(true);
    // To where it already is first, since the motor still reports what the last test had it aim for.
    aimAt(io, Rotations.of(0), reference -> Math.abs(reference) < 0.01);
    return aimAt(io, Rotations.of(1), reference -> reference > 0.05);
  }

  /** Sends the motor to {@code target} until its controller is aiming for what {@code done} accepts. */
  private static double aimAt(TalonFXAngleMechanismIO io, Angle target, DoublePredicate done)
      throws InterruptedException {
    var reference = s_motor.getClosedLoopReference();
    for (int i = 0; i < 100; i++) {
      Unmanaged.feedEnable(100);
      io.setTargetAngle(target);
      Thread.sleep(10);
      reference.refresh();
      if (done.test(reference.getValue())) {
        break;
      }
    }
    return reference.getValue();
  }

  @Test
  void aMotorWithoutAProfileGoesStraightForTheTarget() throws InterruptedException {
    assertEquals(1, aimedAtSoonAfterBeingSentATurnAway(
        limitedTo(Rotations.of(-2), Rotations.of(2))), 1e-3);
  }

  @Test
  void aMotorWithAProfileIsLedThere() throws InterruptedException {
    var config = limitedTo(Rotations.of(-2), Rotations.of(2));
    config.MotionMagic.withMotionMagicCruiseVelocity(0.5).withMotionMagicAcceleration(5);

    // Two seconds for the whole turn, so it has a long way to go yet.
    double reference = aimedAtSoonAfterBeingSentATurnAway(config);
    assertTrue(reference > 0.04 && reference < 0.5, "aiming for " + reference);
  }

  @Test
  void restartingTheCodeKeepsTheZeroWhateverOffsetWasStored() throws InterruptedException {
    var io = new TalonFXAngleMechanismIO(kMotorId, kBus, limitedTo(Degrees.of(0), Degrees.of(40)));
    turnTo(Degrees.of(90));
    assertReads(io, Degrees.of(90));
    io.zero();
    turnTo(Degrees.of(110));
    assertReads(io, Degrees.of(20));

    // One left over from when the zero was kept as an offset, handed over as the mechanism is built.
    var restarted = new TalonFXAngleMechanismIO(
        kMotorId, kBus, limitedTo(Degrees.of(0), Degrees.of(40)));
    restarted.setZeroOffset(Degrees.of(90));
    Thread.sleep(100);

    assertReads(restarted, Degrees.of(20));
    assertLimits(0, 40);
  }

  @Test
  void theConfiguredGainsAreTheOnesInTheCodeWhateverHasBeenTuned() {
    var config = limitedTo(Degrees.of(0), Degrees.of(40));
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

  private static TalonFXConfiguration configOnTheDevice() {
    var config = new TalonFXConfiguration();
    s_motor.getConfigurator().refresh(config);
    return config;
  }
}
