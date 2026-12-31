package first.robot.util;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

import choreo.util.ChoreoAllianceFlipUtil.Flipper;

/**
 * Where things are on the field, in WPILib's 2027 coordinates.
 *
 * <p>The origin is the center of the field, at floor level. +X points at the blue alliance's wall, +Y
 * is to the left when facing that way, and a heading of zero faces along +X. Both alliances use the
 * same coordinates.
 */
public final class FieldConstants {
  public static final Field FIELD = Fields.DEFAULT_FIELD.loadField();
  public static final Distance FIELD_LENGTH = Meters.of(FIELD.getFieldLength());
  public static final Distance FIELD_WIDTH = Meters.of(FIELD.getFieldWidth());

  private static final double HUB_DISTANCE_FROM_ALLIANCE_WALL_METERS = 4.6256194;
  private static final Translation3d BLUE_HUB_POSITION = new Translation3d(
      FIELD_LENGTH.in(Meters) / 2.0 - HUB_DISTANCE_FROM_ALLIANCE_WALL_METERS,
      0.0,
      1.8);

  /** How long the robot drives itself at the start of a match. */
  public static final Time AUTO_LENGTH = Seconds.of(20);

  /** Where the robot starting line is, which is the far edge of the alliance zone. */
  private static final double STARTING_LINE_DISTANCE_FROM_ALLIANCE_WALL_METERS = Inches.of(158.6).in(Meters);

  /** How far from its own wall an alliance's passes land. */
  private static final double PASS_DISTANCE_FROM_ALLIANCE_WALL_METERS = 1.5;

  /** How far to one side of the hub passes land, so that they go past it and not into it. */
  private static final double PASS_DISTANCE_FROM_HUB_CENTER_METERS = 1.3;

  private FieldConstants() {
  }

  /** This alliance's own hub. Blue until the driver station says otherwise. */
  public static Translation3d getHubPosition3d() {
    return isRedAlliance() ? Flipper.FRC_CURRENT.flip(BLUE_HUB_POSITION) : BLUE_HUB_POSITION;
  }

  public static Translation2d getHubPosition2d() {
    return getHubPosition3d().toTranslation2d();
  }

  /**
   * Where on the floor to pass fuel to: near this alliance's own wall, on whichever side of the hub the
   * robot is.
   *
   * @param robotY where the robot is across the field
   */
  public static Translation3d getPassTarget(double robotY) {
    double distanceFromCenter = FIELD_LENGTH.in(Meters) / 2.0 - PASS_DISTANCE_FROM_ALLIANCE_WALL_METERS;
    double hubY = getHubPosition3d().getY();

    return new Translation3d(
        isRedAlliance() ? -distanceFromCenter : distanceFromCenter,
        robotY > hubY
            ? hubY + PASS_DISTANCE_FROM_HUB_CENTER_METERS
            : hubY - PASS_DISTANCE_FROM_HUB_CENTER_METERS,
        0.0);
  }

  /**
   * Whether the rules let the robot start a match here, which they do if its bumpers overlap the starting
   * line.
   *
   * @param bluePose a pose on the blue side of the field
   * @param robotLength the robot's X extent including bumpers
   * @param robotWidth the robot's Y extent including bumpers
   */
  public static boolean isOnStartingLine(Pose2d bluePose, Distance robotLength, Distance robotWidth) {
    double lineX = FIELD_LENGTH.in(Meters) / 2.0 - STARTING_LINE_DISTANCE_FROM_ALLIANCE_WALL_METERS;
    // How far a corner of the robot reaches along the field. See clampToFieldBounds.
    double reach = (robotLength.in(Meters) * Math.abs(bluePose.getRotation().getCos())
        + robotWidth.in(Meters) * Math.abs(bluePose.getRotation().getSin())) / 2.0;

    return Math.abs(bluePose.getX() - lineX) <= reach;
  }

  /**
   * The heading that points straight away from this alliance's own drivers.
   *
   * <p>Field coordinates are the same for both alliances, and the two sets of drivers face each other
   * across the field. +X points at the blue wall, so a red driver looks along it and a blue driver
   * looks against it. Blue until the driver station says otherwise, like everything else that has to
   * pick.
   */
  public static Rotation2d getAllianceForward() {
    return isRedAlliance() ? Rotation2d.ZERO : Rotation2d.PI;
  }

  private static boolean isRedAlliance() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }

  /**
   * Clamps a pose so that a robot of the given footprint stays entirely inside the field walls.
   *
   * <p>Field geometry lives here rather than in the pose estimator so that the estimator does not
   * need to know what field it is on.
   *
   * @param robotLength the robot's X extent including bumpers
   * @param robotWidth the robot's Y extent including bumpers
   */
  public static Pose2d clampToFieldBounds(Pose2d pose, Distance robotLength, Distance robotWidth) {
    // Half-extents of the rotated robot rectangle. For an L x W
    // rectangle rotated by theta:
    //   halfExtentX = (|L*cos| + |W*sin|) / 2
    //   halfExtentY = (|L*sin| + |W*cos|) / 2
    Rotation2d rotation = pose.getRotation();
    double cos = Math.abs(rotation.getCos());
    double sin = Math.abs(rotation.getSin());
    double length = robotLength.in(Meters);
    double width = robotWidth.in(Meters);

    double halfExtentX = (length * cos + width * sin) / 2.0;
    double halfExtentY = (length * sin + width * cos) / 2.0;

    // How far the robot's center can get from the field's before a corner of it touches a wall.
    double maxX = FIELD_LENGTH.in(Meters) / 2.0 - halfExtentX;
    double maxY = FIELD_WIDTH.in(Meters) / 2.0 - halfExtentY;

    return new Pose2d(
        new Translation2d(
            Math.clamp(pose.getX(), -maxX, maxX),
            Math.clamp(pose.getY(), -maxY, maxY)),
        rotation);
  }
}
