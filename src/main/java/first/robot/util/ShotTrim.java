package first.robot.util;

import static org.wpilib.units.Units.Degrees;

import org.wpilib.units.measure.Angle;

/**
 * Small corrections to every shot, for when the robot shoots a little differently from the day its
 * {@link ShotProfile} was measured: a new flywheel wheel, a turret zeroed slightly off, worn fuel.
 *
 * @param flywheelScale what the flywheel speed is multiplied by
 * @param hoodOffset added to the hood angle
 * @param turretOffset added to the turret angle, so positive aims further left
 * @param timeOfFlightScale what the time of flight is multiplied by, which is how far shots lead a target
 *     while the robot is moving. It changes nothing while the robot is still
 */
public record ShotTrim(
    double flywheelScale, Angle hoodOffset, Angle turretOffset, double timeOfFlightScale) {
  /** Shots exactly as the profile has them. */
  public static final ShotTrim kNone = new ShotTrim(1.0, Degrees.zero(), Degrees.zero(), 1.0);
}
