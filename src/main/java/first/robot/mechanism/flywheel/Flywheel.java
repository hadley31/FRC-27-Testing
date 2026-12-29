package first.robot.mechanism.flywheel;

import org.wpilib.units.measure.AngularVelocity;

import first.lib.mechanism.angularvelocity.AngularVelocityMechanism;
import first.lib.mechanism.angularvelocity.AngularVelocityMechanismIO;
import first.robot.mechanism.MechanismConstants;

public class Flywheel extends AngularVelocityMechanism<AngularVelocityMechanismIO> {
  public Flywheel(AngularVelocityMechanismIO io) {
    super(io);
  }

  @Override
  public AngularVelocity getDefaultTolerance() {
    return MechanismConstants.kFlywheelTolerance;
  }
}
