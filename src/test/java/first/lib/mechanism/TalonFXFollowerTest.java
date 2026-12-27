package first.lib.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Rotations;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;

import first.lib.mechanism.angle.TalonFXAngleMechanismIO;
import first.lib.mechanism.angle.TalonFXFusedCANcoderAngleMechanismIO;
import first.lib.mechanism.position.TalonFXFusedCANcoderPositionMechanismIO;

/**
 * Covers the second motor on the mechanisms that go to a place, against simulated ones.
 *
 * <p>These have travel limits, which a follower must not be given: its own encoder is never zeroed, so
 * it would stop pushing somewhere the mechanism is still allowed to be.
 */
class TalonFXFollowerTest {
  private static final CANBus kBus = new CANBus("sim");

  private static final double kRotorToSensorRatio = 5.0;
  private static final double kSensorToMechanismRatio = 2.0;
  private static final double kGearRatio = kRotorToSensorRatio * kSensorToMechanismRatio;

  private static final Gains kGains = new Gains(0, 0, 0, 0, 100, 0, 0);

  @BeforeAll
  static void initHal() {
    // Phoenix needs the HAL up before it will bring its simulated CAN bus up.
    HAL.initialize();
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

  /** Limited to a rotation either way. */
  private static TalonFXConfiguration limited() {
    var config = new TalonFXConfiguration();
    config.CurrentLimits.withStatorCurrentLimit(70);
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(-1).withReverseSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(1).withForwardSoftLimitEnable(true);
    return config;
  }

  private static TalonFXConfiguration limitedBehindACANcoder() {
    var config = limited();
    config.Feedback
        .withRotorToSensorRatio(kRotorToSensorRatio)
        .withSensorToMechanismRatio(kSensorToMechanismRatio);
    return config;
  }

  /**
   * Checks that the follower pushes with its leader when its own encoder reads past the limits.
   *
   * <p>Measured as the voltage at the simulated motors' terminals. What a follower reports about
   * itself is relative to its leader, so it says the same thing whichever way round it is mounted.
   */
  private static void assertFollows(
      int leaderId, int followerId, MotorAlignmentValue alignment, Runnable moveForward)
      throws InterruptedException {
    double direction = alignment == MotorAlignmentValue.Opposed ? -1 : 1;

    try (var leader = new TalonFX(leaderId, kBus); var follower = new TalonFX(followerId, kBus)) {
      var config = new TalonFXConfiguration();
      follower.getConfigurator().refresh(config);
      assertEquals(70, config.CurrentLimits.StatorCurrentLimit, 1e-6,
          "the follower should be limited like the leader");
      assertFalse(config.SoftwareLimitSwitch.ForwardSoftLimitEnable);
      assertFalse(config.SoftwareLimitSwitch.ReverseSoftLimitEnable);
      assertEquals(FeedbackSensorSourceValue.RotorSensor, config.Feedback.FeedbackSensorSource);
      assertEquals(kGearRatio, config.Feedback.SensorToMechanismRatio, 1e-6);

      follower.getSimState().setRawRotorPosition(direction * 3 * kGearRatio);
      follower.getSimState().setSupplyVoltage(12);
      leader.getSimState().setSupplyVoltage(12);
      setEnabled(true);

      // Long enough for the follower to have seen both its encoder and the leader's output.
      for (int i = 0; i < 25; i++) {
        Unmanaged.feedEnable(100);
        moveForward.run();
        Thread.sleep(20);
      }

      double leaderVolts = leader.getSimState().getMotorVoltage();
      double followerVolts = follower.getSimState().getMotorVoltage();
      assertTrue(leaderVolts > 0.5, "the leader should be driving forward, but was at " + leaderVolts + " V");
      assertTrue(followerVolts / leaderVolts * direction > 0.5,
          "the follower should be pushing the same way, but was at " + followerVolts + " V");
    }
  }

  @Test
  void anAngleMechanismsFollowerPushesWithIt() throws InterruptedException {
    var config = limited();
    config.Feedback.withSensorToMechanismRatio(kGearRatio);
    var io = new TalonFXAngleMechanismIO(50, kBus, config)
        .withFollower(51, MotorAlignmentValue.Opposed);
    io.setGains(kGains);

    assertFollows(50, 51, MotorAlignmentValue.Opposed, () -> io.setTargetAngle(Rotations.of(0.5)));
  }

  @Test
  void aCANcoderAngleMechanismsFollowerPushesWithIt() throws InterruptedException {
    var io = new TalonFXFusedCANcoderAngleMechanismIO(
        52, 53, kBus, limitedBehindACANcoder(), new CANcoderConfiguration())
        .withFollower(54, MotorAlignmentValue.Aligned);
    io.setGains(kGains);

    assertFollows(52, 54, MotorAlignmentValue.Aligned, () -> io.setTargetAngle(Rotations.of(0.5)));
  }

  @Test
  void aCANcoderPositionMechanismsFollowerPushesWithIt() throws InterruptedException {
    var io = new TalonFXFusedCANcoderPositionMechanismIO(
        55, 56, kBus, Inches.of(5.5), limitedBehindACANcoder(), new CANcoderConfiguration())
        .withFollower(57, MotorAlignmentValue.Opposed);
    io.setGains(kGains);

    assertFollows(55, 57, MotorAlignmentValue.Opposed, () -> io.setTargetPosition(Inches.of(2.75)));
  }
}
