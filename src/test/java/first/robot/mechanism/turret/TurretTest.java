package first.robot.mechanism.turret;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.Degrees;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

import first.lib.mechanism.Gains;
import first.lib.mechanism.angle.AngleMechanismIO;
import first.lib.mechanism.angle.AngleMechanismInputsAutoLogged;
import first.lib.tuning.TrackedTunables;

/** Pins that every direction is asked for as an angle the turret can actually reach. */
class TurretTest {
  /** Remembers what it was told and moves nothing. */
  private static final class RecordingIO implements AngleMechanismIO {
    private Angle m_target = Degrees.zero();

    @Override
    public void updateInputs(AngleMechanismInputsAutoLogged inputs) {
    }

    @Override
    public void setTargetAngle(Angle angle) {
      m_target = angle;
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

  private final RecordingIO m_io = new RecordingIO();
  private Turret m_turret;

  @BeforeAll
  static void initializeHal() {
    HAL.initialize();
    DriverStationBackend.refreshData();
  }

  @BeforeEach
  void newTurret() {
    TrackedTunables.reset();
    m_turret = new Turret(m_io);
  }

  private void assertCommanded(double expected, double requested) {
    m_turret.setTarget(Degrees.of(requested));
    assertEquals(expected, m_io.m_target.in(Degrees), 1e-9, "asked for " + requested);
    assertEquals(
        expected, m_turret.getTarget().orElseThrow().in(Degrees), 1e-9, "what the turret is compared with");
  }

  @Test
  void aReachableAngleIsLeftAlone() {
    assertCommanded(0, 0);
    assertCommanded(-89, -89);
    assertCommanded(269, 269);
  }

  @Test
  void anUnreachableAngleBecomesTheSameDirectionWithinTravel() {
    // Aiming works in -180 to 180, so everything behind and to the right arrives out of reach.
    assertCommanded(225, -135);
    assertCommanded(181, -179);
    assertCommanded(0, 360);
    assertCommanded(-45, 315);
  }
}
