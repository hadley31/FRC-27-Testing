package first.robot.mechanism.hood;

import org.wpilib.units.measure.Angle;

import first.lib.mechanism.angle.AngleMechanism;
import first.lib.mechanism.angle.AngleMechanismIO;
import first.robot.mechanism.MechanismConstants;

public class Hood extends AngleMechanism<AngleMechanismIO> {
  public Hood(AngleMechanismIO io) {
    super(io);
  }

  @Override
  public Angle getDefaultTolerance() {
    return MechanismConstants.kHoodTolerance;
  }
}
