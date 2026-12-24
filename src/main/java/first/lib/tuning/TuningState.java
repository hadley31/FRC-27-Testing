package first.lib.tuning;

import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.units.Measure;

import first.lib.mechanism.Gains;

/**
 * A tunable setpoint and its gains, shared by every mechanism's tuning command.
 *
 * <p>All of them persist -- see {@link TrackedTunables} -- so a tuning session survives a reboot.
 * They are named after the mechanism, so a {@code Turret} gets {@code Tuning/Turret/Setpoint}
 * alongside {@code Tuning/Turret/kP}.
 *
 * <p>There is nothing to refresh. AdvantageKit applies every edit that has arrived in one pass
 * before the loop starts, so the setpoint and all seven gains always come from the same moment.
 *
 * @param <U> the measure this mechanism's setpoint is expressed in
 */
public class TuningState<U extends Measure<?>> {
  private final Tunable<U> m_setpoint;
  private final TunableDouble m_kS;
  private final TunableDouble m_kV;
  private final TunableDouble m_kA;
  private final TunableDouble m_kG;
  private final TunableDouble m_kP;
  private final TunableDouble m_kI;
  private final TunableDouble m_kD;

  /**
   * @param mechanismName the name this mechanism's values are filed under
   * @param initialSetpoint the setpoint until one has been saved
   * @param codeGains the gains until others have been saved
   */
  public TuningState(String mechanismName, U initialSetpoint, Gains codeGains) {
    String prefix = "Tuning/" + mechanismName;

    m_setpoint = TrackedTunables.addPersistentMeasure(prefix + "/Setpoint", initialSetpoint);
    m_kS = TrackedTunables.addPersistentDouble(prefix + "/kS", codeGains.kS());
    m_kV = TrackedTunables.addPersistentDouble(prefix + "/kV", codeGains.kV());
    m_kA = TrackedTunables.addPersistentDouble(prefix + "/kA", codeGains.kA());
    m_kG = TrackedTunables.addPersistentDouble(prefix + "/kG", codeGains.kG());
    m_kP = TrackedTunables.addPersistentDouble(prefix + "/kP", codeGains.kP());
    m_kI = TrackedTunables.addPersistentDouble(prefix + "/kI", codeGains.kI());
    m_kD = TrackedTunables.addPersistentDouble(prefix + "/kD", codeGains.kD());
  }

  /** The current setpoint. */
  public U setpoint() {
    return m_setpoint.get();
  }

  /** Writes a setpoint back out to the dashboard. */
  public void setSetpoint(U setpoint) {
    m_setpoint.set(setpoint);
  }

  /** The current gains, as plain numbers for an IO implementation to apply. */
  public Gains gains() {
    return new Gains(
        m_kS.get(), m_kV.get(), m_kA.get(), m_kG.get(), m_kP.get(), m_kI.get(), m_kD.get());
  }
}
