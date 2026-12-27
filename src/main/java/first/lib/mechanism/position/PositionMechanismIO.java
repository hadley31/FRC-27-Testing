package first.lib.mechanism.position;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.InchesPerSecond;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

import first.lib.mechanism.ZeroableMechanismIO;

/**
 * Reads and commands a mechanism's position along its travel, in the zeroed frame.
 *
 * <p>{@link ZeroableMechanismIO} is where the raw sensor reading lives: {@code currentPosition} below
 * is already offset and so is what {@link #setTargetPosition} takes, so nothing above an
 * implementation of this has a raw encoder value to get wrong.
 */
public interface PositionMechanismIO
    extends ZeroableMechanismIO<PositionMechanismInputsAutoLogged, Distance> {
  /**
   * Everything a {@link PositionMechanismIO} reports each loop. {@code @AutoLog} generates
   * {@link PositionMechanismInputsAutoLogged}, which adds the serialization the logger needs.
   */
  @AutoLog
  public static class PositionMechanismInputs {
    public Distance currentPosition = Inches.zero();
    public LinearVelocity currentVelocity = InchesPerSecond.zero();
  }

  public void setTargetPosition(Distance position);

  @Override
  public default Distance zero() {
    return zero(Inches.zero());
  }
}
