package first.robot.mechanism.turret;

import static org.wpilib.units.Units.Degrees;

import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;

import first.lib.mechanism.angle.AngleMechanism;
import first.lib.mechanism.angle.AngleMechanismIO;
import first.robot.mechanism.MechanismConstants;

/** The turret's yaw. Zero points the bore straight ahead, and it turns counterclockwise from there. */
public class Turret extends AngleMechanism<AngleMechanismIO> {
  public Turret(AngleMechanismIO io) {
    super(io);
  }

  /**
   * Points the bore at {@code angle}, by whichever turn of it the turret can reach.
   *
   * <p>A direction has many names -- 225 degrees and -135 are the same one -- and whoever is aiming
   * has no reason to know which of them is inside the turret's travel. Handing over the wrong one
   * would run the turret to a travel limit and leave it there.
   */
  @Override
  public void setTarget(Angle angle) {
    super.setTarget(Degrees.of(MathUtil.inputModulus(
        angle.in(Degrees),
        MechanismConstants.kTurretMinAngle.in(Degrees),
        MechanismConstants.kTurretMaxAngle.in(Degrees))));
  }

  @Override
  protected Angle getHomeMeasurement() {
    return MechanismConstants.kTurretHomeAngle;
  }

  @Override
  public Angle getDefaultTolerance() {
    return MechanismConstants.kTurretTolerance;
  }
}
