package first.lib.mechanism;

import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * Base IO interface for every mechanism: the commands that are common to all of them, on top of
 * the {@link LoggedComponentIO} reporting contract.
 *
 * @param <I> the inputs class this IO populates
 */
public interface G3MechanismIO<I extends LoggableInputs> extends LoggedComponentIO<I> {
  /**
   * The gains this IO was built with, which is what the code says they should be. They are where tuning
   * starts from, and what the mechanism runs until something else has been saved.
   */
  public Gains getConfiguredGains();

  public void setGains(Gains gains);

  /**
   * Puts a fixed voltage across the motor, with no target and none of the gains. The motor speeds up
   * until it is making as much itself, so this limits how fast it goes. Its limits still apply.
   */
  public void setVoltage(Voltage voltage);

  /**
   * Puts a fixed current through the motor, with no target and none of the gains. That is a fixed torque
   * whatever the speed, so a motor with little to push against runs away with it. Its limits still apply.
   */
  public void setCurrent(Current current);

  public void halt();
}
