package first.lib.mechanism;

import org.littletonrobotics.junction.inputs.LoggableInputs;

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

  public void halt();
}
