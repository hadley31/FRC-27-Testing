package first.lib.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.measure.Angle;

import first.lib.mechanism.angle.AngleMechanism;
import first.lib.mechanism.angle.AngleMechanismIO;
import first.lib.mechanism.angle.AngleMechanismInputsAutoLogged;
import first.lib.tuning.TunableServer;

/**
 * Covers when {@link G3Mechanism#tuningCommand()} writes gains. On a Talon that is a blocking CAN
 * config write that retries, so one per loop overruns every loop it runs in, and none at all is a
 * tuning session where nothing the person types does anything.
 */
class TuningCommandTest {
  private static final class RecordingIO implements AngleMechanismIO {
    private final List<Gains> m_gains = new ArrayList<>();
    private Angle m_target = Degrees.of(0);

    @Override
    public void updateInputs(AngleMechanismInputsAutoLogged inputs) {
    }

    @Override
    public void setTargetAngle(Angle angle) {
      m_target = angle;
    }

    @Override
    public Angle zero() {
      return Degrees.of(0);
    }

    @Override
    public void setZeroOffset(Angle offset) {
    }

    @Override
    public void setGains(Gains gains) {
      m_gains.add(gains);
    }

    @Override
    public void halt() {
    }
  }

  private static final class Arm extends AngleMechanism<RecordingIO> {
    Arm() {
      super(new RecordingIO());
    }
  }

  private TunableServer m_server;

  @BeforeEach
  void setUp() {
    assertTrue(HAL.initialize(), "HAL failed to initialize");
    m_server = new TunableServer();
    // A command that requires a mechanism is refused while the robot is disabled.
    setEnabled(true);
  }

  @AfterEach
  void tearDown() {
    setEnabled(false);
    m_server.close();
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setDsAttached(enabled);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  private static Gains withKP(double kP) {
    return new Gains(0, 0, 0, 0, kP, 0, 0);
  }

  @Test
  void gainsAreWrittenOnceOnEntryAndOncePerEdit() {
    var arm = new Arm();
    var written = arm.getIO().m_gains;
    var scheduler = Scheduler.getDefault();
    Command tuning = arm.tuningCommand();

    // Edited before the command starts, which is the usual order: type a gain, press the button.
    m_server.edit("/Tunables/Tuning/Arm/kP", 2.0);

    scheduler.schedule(tuning);
    for (int loop = 0; loop < 5; loop++) {
      scheduler.run();
    }
    assertEquals(List.of(withKP(2)), written);

    m_server.edit("/Tunables/Tuning/Arm/kP", 3.0);
    m_server.edit("/Tunables/Tuning/Arm/Setpoint", Degrees.of(45).in(Radians));
    for (int loop = 0; loop < 5; loop++) {
      scheduler.run();
    }
    assertEquals(List.of(withKP(2), withKP(3)), written);
    assertEquals(45.0, arm.getIO().m_target.in(Degrees), 1e-9);

    // Something else may have configured the motor in between, so starting again writes again.
    scheduler.cancel(tuning);
    scheduler.run();
    scheduler.schedule(tuning);
    scheduler.run();
    assertEquals(List.of(withKP(2), withKP(3), withKP(3)), written);
  }
}
