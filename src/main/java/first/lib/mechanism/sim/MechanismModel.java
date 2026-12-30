package first.lib.mechanism.sim;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/**
 * What a mechanism does with its motor's voltage, for simulation. It knows nothing of whose motor that
 * is.
 *
 * <p>It has no friction or weight of its own. Whatever moves it takes those off the voltage first.
 *
 * <p>Everything is in turns of the output, with forwards positive. For an elevator that is its drum.
 */
public interface MechanismModel {
  /** Moves the mechanism on by {@code elapsed}, with {@code voltage} across its motor all the while. */
  public void update(Voltage voltage, Time elapsed);

  public Angle getAngle();

  public AngularVelocity getAngularVelocity();
}
