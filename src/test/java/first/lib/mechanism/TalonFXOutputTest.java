package first.lib.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Volts;

import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.IntFunction;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;

import first.lib.mechanism.angle.TalonFXAngleMechanismIO;
import first.lib.mechanism.angle.TalonFXFusedCANcoderAngleMechanismIO;
import first.lib.mechanism.angularvelocity.TalonFXAngularVelocityMechanismIO;
import first.lib.mechanism.position.TalonFXFusedCANcoderPositionMechanismIO;
import first.lib.mechanism.position.TalonFXPositionMechanismIO;

/** Covers a motor that is given a voltage or a current rather than somewhere to go, against simulated ones. */
class TalonFXOutputTest {
  private static final CANBus kBus = new CANBus("sim");

  /** Every kind of TalonFX mechanism, from the motor's id. Its CANcoder, if it has one, has the next. */
  private static final List<IntFunction<G3MechanismIO<?>>> kMechanisms = List.of(
      id -> new TalonFXAngularVelocityMechanismIO(id, kBus, limited()),
      id -> new TalonFXAngleMechanismIO(id, kBus, limited()),
      id -> new TalonFXPositionMechanismIO(id, kBus, Inches.of(1), limited()),
      id -> new TalonFXFusedCANcoderAngleMechanismIO(
          id, id + 1, kBus, limited(), new CANcoderConfiguration()),
      id -> new TalonFXFusedCANcoderPositionMechanismIO(
          id, id + 1, kBus, Inches.of(1), limited(), new CANcoderConfiguration()));

  @BeforeAll
  static void initHal() {
    HAL.initialize();
  }

  @BeforeEach
  void enable() {
    setEnabled(true);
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

  /** To a rotation either way. */
  private static TalonFXConfiguration limited() {
    var config = new TalonFXConfiguration();
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(-1).withReverseSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(1).withForwardSoftLimitEnable(true);
    return config;
  }

  /** Keeps asking for the same thing until the motor is doing what it should, or has had two seconds to. */
  private static void assertSettles(
      double expected, double tolerance, DoubleSupplier measured, Runnable request, String what)
      throws InterruptedException {
    for (int i = 0; i < 100 && Math.abs(measured.getAsDouble() - expected) > tolerance; i++) {
      Unmanaged.feedEnable(100);
      request.run();
      Thread.sleep(20);
    }
    assertEquals(expected, measured.getAsDouble(), tolerance, what);
  }

  @Test
  void everyKindOfMechanismCanBeGivenEither() throws InterruptedException {
    for (int i = 0; i < kMechanisms.size(); i++) {
      int id = 30 + 2 * i;
      var io = kMechanisms.get(i).apply(id);

      try (var motor = new TalonFX(id, kBus)) {
        var sim = motor.getSimState();
        sim.setSupplyVoltage(12);
        var current = motor.getTorqueCurrent();
        DoubleSupplier amps = () -> current.refresh().getValueAsDouble();

        assertSettles(1, 0.1, sim::getMotorVoltage, () -> io.setVoltage(Volts.of(1)), "volts, for " + io);
        assertSettles(-1, 0.1, sim::getMotorVoltage, () -> io.setVoltage(Volts.of(-1)), "volts, for " + io);
        assertSettles(15, 1, amps, () -> io.setCurrent(Amps.of(15)), "amps, for " + io);
        assertSettles(-15, 1, amps, () -> io.setCurrent(Amps.of(-15)), "amps, for " + io);
        assertSettles(0, 0.1, amps, io::halt, "amps once halted, for " + io);
      }
    }
  }

  @Test
  void neitherPushesAMechanismPastTheEndOfItsTravel() throws InterruptedException {
    var io = new TalonFXAngleMechanismIO(42, kBus, limited());

    try (var motor = new TalonFX(42, kBus)) {
      var sim = motor.getSimState();
      sim.setSupplyVoltage(12);
      assertSettles(1, 0.1, sim::getMotorVoltage, () -> io.setVoltage(Volts.of(1)), "within its travel");

      sim.setRawRotorPosition(1.5);
      assertSettles(0, 0.01, sim::getMotorVoltage, () -> io.setVoltage(Volts.of(1)), "further out");
      assertSettles(-1, 0.1, sim::getMotorVoltage, () -> io.setVoltage(Volts.of(-1)), "back in");
      assertSettles(0, 0.01, sim::getMotorVoltage, () -> io.setCurrent(Amps.of(15)), "further out");
    }
  }

  @Test
  void aFollowerPushesWithItsLeader() throws InterruptedException {
    var io = new TalonFXAngularVelocityMechanismIO(44, kBus, limited())
        .withFollower(45, MotorAlignmentValue.Opposed);

    try (var leader = new TalonFX(44, kBus); var follower = new TalonFX(45, kBus)) {
      leader.getSimState().setSupplyVoltage(12);
      var sim = follower.getSimState();
      sim.setSupplyVoltage(12);

      // Facing its leader, so it pushes the same way by turning the other.
      assertSettles(-1, 0.1, sim::getMotorVoltage, () -> io.setVoltage(Volts.of(1)), "volts");
      double held = sim.getMotorVoltage();
      assertSettles(-held / 2, 0.1, sim::getMotorVoltage, () -> io.setVoltage(Volts.of(-0.5)), "volts");
    }
  }
}
