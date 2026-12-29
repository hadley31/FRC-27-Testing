package first.lib.mechanism.angularvelocity;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecond;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;

import first.lib.mechanism.Gains;

/**
 * Covers the second motor, against simulated ones. Two motors on one shaft that disagree about which
 * way is forward spend everything they have on each other, and all that shows is a wheel that will
 * not spin up.
 *
 * <p>Also covers getting to a speed gradually, for a mechanism configured to.
 */
class TalonFXAngularVelocityMechanismIOTest {
  private static final CANBus kBus = new CANBus("sim");

  @BeforeAll
  static void initHal() {
    HAL.initialize();
  }

  /** Phoenix only drives a simulated motor while the robot is enabled. */
  @BeforeEach
  void enable() {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    setEnabled(true);
  }

  @AfterEach
  void disable() {
    setEnabled(false);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  /**
   * The follower's output as a multiple of the leader's, once the leader is asked to spin.
   *
   * <p>Measured as the voltage at the simulated motors' terminals. What a follower reports about
   * itself is relative to its leader, so it says the same thing whichever way round it is mounted.
   */
  private static double followerOverLeader(int leaderId, int followerId, MotorAlignmentValue alignment)
      throws InterruptedException {
    var config = new TalonFXConfiguration();
    config.CurrentLimits.withStatorCurrentLimit(70);
    var io = new TalonFXAngularVelocityMechanismIO(leaderId, kBus, config)
        .withFollower(followerId, alignment);
    io.setGains(new Gains(0, 0, 0, 0, 5, 0, 0));

    var leader = new TalonFX(leaderId, kBus);
    var follower = new TalonFX(followerId, kBus);
    leader.getSimState().setSupplyVoltage(12);
    follower.getSimState().setSupplyVoltage(12);

    var followerConfig = new TalonFXConfiguration();
    follower.getConfigurator().refresh(followerConfig);
    assertEquals(70, followerConfig.CurrentLimits.StatorCurrentLimit, 1e-6,
        "the follower should be limited like the leader");

    double leaderVolts = 0;
    double followerVolts = 0;
    for (int i = 0; i < 100 && (Math.abs(leaderVolts) < 0.5 || Math.abs(followerVolts) < 0.5); i++) {
      Unmanaged.feedEnable(100);
      io.setTargetAngularVelocity(RPM.of(600));
      Thread.sleep(20);
      leaderVolts = leader.getSimState().getMotorVoltage();
      followerVolts = follower.getSimState().getMotorVoltage();
    }

    assertTrue(leaderVolts > 0.5, "the leader should be driving forward, but was at " + leaderVolts + " V");
    return followerVolts / leaderVolts;
  }

  @Test
  void aFollowerFacingTheLeaderTurnsTheOtherWay() throws InterruptedException {
    assertTrue(followerOverLeader(43, 44, MotorAlignmentValue.Opposed) < -0.5);
  }

  @Test
  void aFollowerMountedTheSameWayRoundTurnsTheSameWay() throws InterruptedException {
    assertTrue(followerOverLeader(45, 46, MotorAlignmentValue.Aligned) > 0.5);
  }

  /**
   * The speed the motor is holding itself to, half a second after it is asked for 30 turns a second.
   *
   * @param acceleration in rotations per second squared, or zero for none
   */
  private static double speedHeldToAfterHalfASecond(int id, double acceleration) throws InterruptedException {
    var config = new TalonFXConfiguration();
    config.Slot0.withKP(1);
    config.MotionMagic.withMotionMagicAcceleration(acceleration);
    var io = new TalonFXAngularVelocityMechanismIO(id, kBus, config);

    try (var motor = new TalonFX(id, kBus)) {
      motor.getSimState().setSupplyVoltage(12);
      var reference = motor.getClosedLoopReference();
      for (int i = 0; i < 100 && reference.refresh().getValue() == 0; i++) {
        Unmanaged.feedEnable(100);
        io.setTargetAngularVelocity(RotationsPerSecond.of(30));
        Thread.sleep(5);
      }
      for (int i = 0; i < 25; i++) {
        Unmanaged.feedEnable(100);
        io.setTargetAngularVelocity(RotationsPerSecond.of(30));
        Thread.sleep(20);
      }
      double held = reference.refresh().getValue();

      io.halt();
      Thread.sleep(100);
      assertEquals(ControlModeValue.NeutralOut, motor.getControlMode().refresh().getValue(),
          "stopping is not ramped");
      return held;
    }
  }

  @Test
  void aConfiguredAccelerationRampsTheSpeed() throws InterruptedException {
    // Half a second at 20 per second squared, and however late the computer was in getting there.
    assertEquals(11, speedHeldToAfterHalfASecond(47, 20), 4);
  }

  @Test
  void withoutOneTheWholeSpeedIsAskedForAtOnce() throws InterruptedException {
    assertEquals(30, speedHeldToAfterHalfASecond(48, 0), 0.1);
  }
}
