package first.lib.mechanism.position;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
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
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;

import first.lib.mechanism.Gains;

/**
 * Covers the conversion between the motor's rotations and the mechanism's distances, against a
 * simulated TalonFX.
 *
 * <p>Each direction is checked at the motor rather than by a round trip through the IO, which would
 * agree with itself however wrong the conversion was.
 */
class TalonFXPositionMechanismIOTest {
  private static final CANBus kBus = new CANBus("sim");

  /** An id nothing else in the test suite claims. */
  private static final int kMotorId = 47;

  private static final double kGearRatio = 10.0;

  /** Not one, and not a whole number of anything, so that leaving it out cannot go unnoticed. */
  private static final Distance kTravelPerRotation = Inches.of(5.5);

  private static final double kToleranceRotations = 0.001;
  private static final double kToleranceInches = 0.01;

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
    moveMotorTo(0, 0);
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

  /** In rotations of the output from where the test started. */
  private static void moveMotorTo(double rotations, double rotationsPerSecond) {
    s_motor.getSimState().setRawRotorPosition(rotations * kGearRatio);
    s_motor.getSimState().setRotorVelocity(rotationsPerSecond * kGearRatio);
  }

  /** With limits further out than any of these goes, since there have to be some. */
  private static TalonFXConfiguration geared() {
    var config = new TalonFXConfiguration();
    config.Feedback.withSensorToMechanismRatio(kGearRatio);
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(-1000).withReverseSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(1000).withForwardSoftLimitEnable(true);
    return config;
  }

  /** From the bottom to ten rotations up, which is 55 inches. */
  private static TalonFXConfiguration limited() {
    var config = geared();
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(0)
        .withForwardSoftLimitThreshold(10);
    return config;
  }

  private static TalonFXPositionMechanismIO ioWith(TalonFXConfiguration config) {
    return new TalonFXPositionMechanismIO(kMotorId, kBus, kTravelPerRotation, config);
  }

  private static TalonFXConfiguration configOnTheDevice() {
    var config = new TalonFXConfiguration();
    s_motor.getConfigurator().refresh(config);
    return config;
  }

  private static void assertLimits(double min, double max) {
    var limits = configOnTheDevice().SoftwareLimitSwitch;
    assertEquals(min, limits.ReverseSoftLimitThreshold, kToleranceRotations);
    assertEquals(max, limits.ForwardSoftLimitThreshold, kToleranceRotations);
  }

  /** Waits for the motor's reading to catch up with where the simulation put it. */
  private static void assertReads(TalonFXPositionMechanismIO io, Distance expected)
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

  @Test
  void thePositionIsHowFarTheRotationsCarryIt() throws InterruptedException {
    var io = ioWith(geared());

    moveMotorTo(4, 0);
    assertReads(io, Inches.of(22));
  }

  @Test
  void theVelocityIsHowFastTheRotationsCarryIt() throws InterruptedException {
    var io = ioWith(geared());
    var inputs = new PositionMechanismInputsAutoLogged();

    moveMotorTo(0, 2);
    for (int i = 0; i < 100 && inputs.currentVelocity.in(InchesPerSecond) < 10.9; i++) {
      Thread.sleep(10);
      io.updateInputs(inputs);
    }

    assertEquals(11, inputs.currentVelocity.in(InchesPerSecond), 0.1);
  }

  @Test
  void theTargetReachesTheMotorInRotationsOfTheOutput() throws InterruptedException {
    var io = ioWith(geared());
    io.setGains(new Gains(0, 0, 0, 0, 5, 0, 0));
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
  void zeroingTakesWhereverItIsNow() throws InterruptedException {
    var io = ioWith(limited());
    moveMotorTo(3, 0);
    assertReads(io, Inches.of(16.5));

    assertEquals(0, io.zero().in(Inches), kToleranceInches);

    assertReads(io, Inches.of(0));
    // Where they were declared, because the motor compares them with a reading that is now zeroed.
    assertLimits(0, 10);
    moveMotorTo(5, 0);
    assertReads(io, Inches.of(11));
  }

  @Test
  void aMechanismThatCannotReachZeroIsZeroedAtItsHome() throws InterruptedException {
    var io = ioWith(limited());
    moveMotorTo(3, 0);
    assertReads(io, Inches.of(16.5));

    assertEquals(0, io.zero(Inches.of(11)).in(Inches), kToleranceInches);

    assertReads(io, Inches.of(11));
    moveMotorTo(4, 0);
    assertReads(io, Inches.of(16.5));
  }

  @Test
  void restartingTheCodeKeepsTheZeroWhateverOffsetWasStored() throws InterruptedException {
    var io = ioWith(limited());
    moveMotorTo(3, 0);
    assertReads(io, Inches.of(16.5));
    io.zero();
    moveMotorTo(5, 0);
    assertReads(io, Inches.of(11));

    // Handed over as the mechanism is built, whether or not it is still true.
    var restarted = ioWith(limited());
    restarted.setZeroOffset(Inches.of(16.5));
    Thread.sleep(100);

    assertReads(restarted, Inches.of(11));
    assertLimits(0, 10);
  }

  @Test
  void tuningChangesTheMotorButNotTheConfiguredGains() {
    var config = geared();
    config.Slot0.withKS(1).withKV(2).withKA(3).withKG(4).withKP(5).withKI(6).withKD(7);
    var io = ioWith(config);

    io.setGains(new Gains(0, 0, 0, 2.5, 50, 0, 0));

    assertEquals(50, configOnTheDevice().Slot0.kP, 1e-6);
    assertEquals(2.5, configOnTheDevice().Slot0.kG, 1e-6);
    assertEquals(new Gains(1, 2, 3, 4, 5, 6, 7), io.getConfiguredGains());
  }

  /**
   * The follower's output as a multiple of the leader's, while the leader climbs within its limits and
   * the follower's own encoder reads well past them.
   *
   * <p>Measured as the voltage at the simulated motors' terminals. What a follower reports about
   * itself is relative to its leader, so it says the same thing whichever way round it is mounted.
   */
  private static double followerOverLeader(int followerId, MotorAlignmentValue alignment)
      throws InterruptedException {
    var config = limited();
    config.CurrentLimits.withStatorCurrentLimit(70);
    var io = ioWith(config).withFollower(followerId, alignment);
    io.setGains(new Gains(0, 0, 0, 0, 20, 0, 0));

    try (var follower = new TalonFX(followerId, kBus)) {
      var followerConfig = new TalonFXConfiguration();
      follower.getConfigurator().refresh(followerConfig);
      assertEquals(70, followerConfig.CurrentLimits.StatorCurrentLimit, 1e-6,
          "the follower should be limited like the leader");
      assertEquals(kGearRatio, followerConfig.Feedback.SensorToMechanismRatio, 1e-6);

      // Twenty rotations up, where the limit is ten. One facing the leader climbs by turning backwards.
      double upwards = alignment == MotorAlignmentValue.Opposed ? -1 : 1;
      follower.getSimState().setRawRotorPosition(upwards * 20 * kGearRatio);
      follower.getSimState().setSupplyVoltage(12);
      s_motor.getSimState().setSupplyVoltage(12);
      moveMotorTo(1, 0);
      setEnabled(true);

      // Long enough for the follower to have seen both its encoder and the leader's output.
      for (int i = 0; i < 25; i++) {
        Unmanaged.feedEnable(100);
        io.setTargetPosition(Inches.of(44));
        Thread.sleep(20);
      }

      double leaderVolts = s_motor.getSimState().getMotorVoltage();
      assertTrue(leaderVolts > 0.5, "the leader should be climbing, but was at " + leaderVolts + " V");
      return follower.getSimState().getMotorVoltage() / leaderVolts;
    }
  }

  @Test
  void aFollowerMountedTheSameWayRoundKeepsPushingPastItsOwnReading() throws InterruptedException {
    assertTrue(followerOverLeader(48, MotorAlignmentValue.Aligned) > 0.5);
  }

  @Test
  void aFollowerFacingTheLeaderKeepsPushingPastItsOwnReading() throws InterruptedException {
    assertTrue(followerOverLeader(49, MotorAlignmentValue.Opposed) < -0.5);
  }
}
