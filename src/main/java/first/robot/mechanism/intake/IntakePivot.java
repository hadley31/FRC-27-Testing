package first.robot.mechanism.intake;

import first.lib.mechanism.angle.AngleMechanism;
import first.lib.mechanism.angle.AngleMechanismIO;
import first.robot.RobotGeometryViz;

/**
 * The intake's deploy pivot: the arm that swings the roller assembly between stowed and floor.
 *
 * <p>Zero is fully deployed, against the lower stop, and the angle grows as the arm folds up. The
 * robot model is drawn deployed too, so {@link RobotGeometryViz} has no offset to subtract.
 */
public class IntakePivot extends AngleMechanism<AngleMechanismIO> {
  public IntakePivot(AngleMechanismIO io) {
    super(io);
  }
}
