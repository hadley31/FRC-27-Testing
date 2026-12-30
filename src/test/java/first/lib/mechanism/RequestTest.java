package first.lib.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Volts;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

import first.lib.mechanism.angle.AngleMechanism;
import first.lib.mechanism.angle.AngleMechanismIO;
import first.lib.mechanism.angle.AngleMechanismInputsAutoLogged;
import first.lib.tuning.TrackedTunables;

/** Covers how the kinds of request a mechanism can be given take over from each other. */
class RequestTest {
  /** Remembers the last thing it was told. */
  private static final class RecordingIO implements AngleMechanismIO {
    private String m_last = "nothing";

    @Override
    public void updateInputs(AngleMechanismInputsAutoLogged inputs) {
    }

    @Override
    public void setTargetAngle(Angle angle) {
      m_last = "%.0f degrees".formatted(angle.in(Degrees));
    }

    @Override
    public void setVoltage(Voltage voltage) {
      m_last = "%.0f volts".formatted(voltage.in(Volts));
    }

    @Override
    public void setCurrent(Current current) {
      m_last = "%.0f amps".formatted(current.in(Amps));
    }

    @Override
    public void halt() {
      m_last = "halt";
    }

    @Override
    public Angle zero(Angle home) {
      return Degrees.zero();
    }

    @Override
    public Angle getConfiguredZeroOffset() {
      return Degrees.zero();
    }

    @Override
    public void setZeroOffset(Angle offset) {
    }

    @Override
    public Gains getConfiguredGains() {
      return Gains.kZero;
    }

    @Override
    public void setGains(Gains gains) {
    }
  }

  private static final class Arm extends AngleMechanism<RecordingIO> {
    Arm() {
      super(new RecordingIO());
    }
  }

  private final Scheduler m_scheduler = Scheduler.getDefault();
  private Arm m_arm;

  @BeforeEach
  void newArm() {
    HAL.initialize();
    TrackedTunables.reset();
    setEnabled(true);
    m_arm = new Arm();
  }

  @AfterEach
  void stop() {
    m_scheduler.cancelAll();
    setEnabled(false);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setDsAttached(enabled);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  private void assertTold(String expected) {
    assertEquals(expected, m_arm.getIO().m_last);
  }

  /** The arm is at zero throughout, so it is on target whenever it has one. */
  @Test
  void nothingButATargetPutsAMechanismOnTarget() {
    Runnable[] others = {
        () -> m_arm.setVoltage(Volts.of(2)), () -> m_arm.setCurrent(Amps.of(10)), m_arm::halt};
    String[] told = {"2 volts", "10 amps", "halt"};

    for (int i = 0; i < others.length; i++) {
      m_arm.setTarget(Degrees.zero());
      assertTold("0 degrees");
      assertTrue(m_arm.isNearTarget());

      others[i].run();
      assertTold(told[i]);
      assertTrue(m_arm.getTarget().isEmpty());
      assertFalse(m_arm.isNearTarget());
    }
  }

  @Test
  void theMotorIsStoppedWhenTheCommandIs() {
    Command[] commands = {
        m_arm.setVoltageCommand(Volts.of(3)).named("Voltage"),
        m_arm.setCurrentCommand(Amps.of(12)).named("Current")};
    String[] told = {"3 volts", "12 amps"};

    for (int i = 0; i < commands.length; i++) {
      m_scheduler.schedule(commands[i]);
      m_scheduler.run();
      assertTold(told[i]);

      m_scheduler.cancel(commands[i]);
      assertTold("halt");
    }
  }

  /** Stopping the motor late would undo what the next command had just asked for. */
  @Test
  void theMotorIsStoppedBeforeTheNextCommandStarts() {
    m_scheduler.schedule(m_arm.setVoltageCommand(Volts.of(3)).named("Voltage"));
    m_scheduler.run();

    // One that asks once, so it would not put things right on the next loop.
    m_scheduler.schedule(m_arm.run(coroutine -> {
      m_arm.setTarget(Degrees.of(25));
      coroutine.park();
    }).named("Ask Once"));
    m_scheduler.run();
    m_scheduler.run();

    assertTold("25 degrees");
    assertEquals(25, m_arm.getTarget().orElseThrow().in(Degrees), 1e-9);
  }

  @Test
  void aCommandFollowsAVoltageThatChanges() {
    double[] volts = {1};
    m_scheduler.schedule(m_arm.setVoltageCommand(() -> Volts.of(volts[0])).named("Voltage"));
    m_scheduler.run();
    assertTold("1 volts");
    volts[0] = 4;
    m_scheduler.run();
    assertTold("4 volts");
  }
}
