package first.lib.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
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
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

import first.lib.mechanism.angle.AngleMechanism;
import first.lib.mechanism.angle.AngleMechanismIO;
import first.lib.mechanism.angle.AngleMechanismInputsAutoLogged;
import first.lib.tuning.TunableServer;

/**
 * Covers when {@link G3Mechanism#tuningCommand()} writes gains. On a Talon that is a blocking CAN
 * config write that retries, so one per loop overruns every loop it runs in, and none at all is a
 * tuning session where nothing the person types does anything.
 *
 * <p>Also covers which gains a mechanism has before anybody presses the button, which is all a match
 * ever sees, and that pressing it does not move anything.
 */
class TuningCommandTest {
  private static final class RecordingIO implements AngleMechanismIO {
    private final Gains m_configured;
    private final List<Gains> m_gains = new ArrayList<>();
    private Angle m_target = Degrees.of(0);

    RecordingIO(Gains configured) {
      m_configured = configured;
    }

    @Override
    public void updateInputs(AngleMechanismInputsAutoLogged inputs) {
    }

    @Override
    public void setTargetAngle(Angle angle) {
      m_target = angle;
    }

    @Override
    public Angle zero(Angle home) {
      return Degrees.of(0);
    }

    @Override
    public Angle getConfiguredZeroOffset() {
      return Degrees.of(0);
    }

    @Override
    public void setZeroOffset(Angle offset) {
    }

    @Override
    public Gains getConfiguredGains() {
      return m_configured;
    }

    @Override
    public void setGains(Gains gains) {
      m_gains.add(gains);
    }

    @Override
    public void setVoltage(Voltage voltage) {
    }

    @Override
    public void setCurrent(Current current) {
    }

    @Override
    public void halt() {
    }
  }

  private static final class Arm extends AngleMechanism<RecordingIO> {
    Arm(Gains configured) {
      super(new RecordingIO(configured));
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
  void savedGainsReachTheMotorWithoutTheTuningCommand() {
    new Arm(Gains.kZero);
    m_server.edit("/Tunables/Arm/kP", 4.0);

    m_server.reboot();
    var arm = new Arm(Gains.kZero);

    assertEquals(List.of(withKP(4)), arm.getIO().m_gains);
  }

  @Test
  void gainsFromCodeAreLeftAloneUntilOthersAreSaved() {
    var before = new Arm(Gains.kZero);
    m_server.update();
    assertEquals(List.of(), before.getIO().m_gains);

    // Gains are written into the code and deployed. The robot has run before, without them.
    m_server.reboot();
    var arm = new Arm(withKP(6));

    assertEquals(withKP(6), arm.getTuningState().gains(), "tuning should start from the code");
    assertEquals(List.of(), arm.getIO().m_gains, "the motor was built with these already");
  }

  @Test
  void gainsAreWrittenOnceOnEntryAndOncePerEdit() {
    var arm = new Arm(Gains.kZero);
    var written = arm.getIO().m_gains;
    var scheduler = Scheduler.getDefault();
    Command tuning = arm.tuningCommand();

    // Edited before the command starts, which is the usual order: type a gain, press the button.
    m_server.edit("/Tunables/Arm/kP", 2.0);

    scheduler.schedule(tuning);
    for (int loop = 0; loop < 5; loop++) {
      scheduler.run();
    }
    assertEquals(List.of(withKP(2)), written);

    m_server.edit("/Tunables/Arm/kP", 3.0);
    m_server.edit("/Tunables/Arm/Setpoint", Degrees.of(45).in(Radians));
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

  @Test
  void tuningStartsWhereverTheMechanismIs() {
    var arm = new Arm(Gains.kZero);
    var scheduler = Scheduler.getDefault();
    Command tuning = arm.tuningCommand();

    // Left on the dashboard from another time.
    m_server.edit("/Tunables/Arm/Setpoint", Degrees.of(45).in(Radians));
    arm.getInputs().currentAngle = Degrees.of(20);
    scheduler.schedule(tuning);
    scheduler.run();
    assertEquals(20.0, arm.getIO().m_target.in(Degrees), 1e-9);

    // It holds still there, rather than following the mechanism as that sags or is pushed.
    arm.getInputs().currentAngle = Degrees.of(15);
    m_server.update();
    scheduler.run();
    assertEquals(20.0, arm.getIO().m_target.in(Degrees), 1e-9);

    m_server.edit("/Tunables/Arm/Setpoint", Degrees.of(30).in(Radians));
    scheduler.run();
    assertEquals(30.0, arm.getIO().m_target.in(Degrees), 1e-9);

    // And starts from wherever it has got to the next time.
    scheduler.cancel(tuning);
    arm.getInputs().currentAngle = Degrees.of(28);
    scheduler.run();
    scheduler.schedule(tuning);
    scheduler.run();
    assertEquals(28.0, arm.getIO().m_target.in(Degrees), 1e-9);
  }

  @Test
  void theDashboardButtonStartsAndStopsTuning() {
    var arm = new Arm(Gains.kZero);
    var scheduler = Scheduler.getDefault();
    String button = "/Tunables/Commands/Arm/Tune";
    assertFalse(m_server.isPressed(button));

    // Twice, because a button that only works once is no use for tuning.
    for (int press = 0; press < 2; press++) {
      m_server.press(button, true);
      scheduler.run();
      assertTrue(m_server.isPressed(button));
      m_server.edit("/Tunables/Arm/Setpoint", Degrees.of(45).in(Radians));
      scheduler.run();
      assertEquals(45.0, arm.getIO().m_target.in(Degrees), 1e-9);

      m_server.press(button, false);
      scheduler.run();
      assertFalse(m_server.isPressed(button));
      arm.setTarget(Degrees.of(0));
    }
  }
}
