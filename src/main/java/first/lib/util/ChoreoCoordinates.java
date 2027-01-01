package first.lib.util;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import choreo.util.ChoreoAllianceFlipUtil;
import choreo.util.ChoreoAllianceFlipUtil.Flipper;

/**
 * Gets Choreo's library to use the same field coordinates as the rest of the robot.
 *
 * <p>Choreo draws and saves paths measured from the blue alliance's corner, with +X toward the red wall, and
 * its library expects that too. Since 2027, WPILib measures from the center of the field, with +X toward the
 * blue wall. The two are half a turn apart, and the corner is half a field away from the center.
 *
 * <p>This is done here so that the {@code choreo} package stays as Choreo wrote it, and a newer version can
 * be copied over it. It does mean that a path Choreo's library loads by itself is still measured from the
 * corner. So load paths with {@link first.lib.auto.AutoPaths}, and do not give an {@code AutoFactory} the
 * name of one.
 *
 * <p>Take this out once Choreo measures from the center as well.
 */
public final class ChoreoCoordinates {
  /**
   * Goes from a place on the field to the same place for the other alliance.
   *
   * <p>Turning a point around the center only negates it. That is what a field with no length or width
   * gives, as each pair of opposite points adds up to zero.
   */
  public static final Flipper ALLIANCE_FLIP = Flipper.rotatedAround(0.0, 0.0);

  /** Choreo's own flipper, as that is the only place outside its library to get the size of its field from. */
  private static final Flipper kBlueCornerToCenter = Flipper.rotatedAround(
      Flipper.FRC_CURRENT.getFieldLength() / 2.0, Flipper.FRC_CURRENT.getFieldWidth() / 2.0);

  private ChoreoCoordinates() {
  }

  /** Has Choreo's library flip and mirror paths around the center. Has to be done before it does either. */
  public static void setUpFlipping() {
    ChoreoAllianceFlipUtil.setFlipper(ALLIANCE_FLIP);
  }

  /** Takes a path as Choreo's library loads it, and measures it from the center of the field. */
  public static Trajectory<SwerveSample> fromBlueCorner(Trajectory<SwerveSample> trajectory) {
    return new Trajectory<>(
        trajectory.name(),
        trajectory.samples().stream().map(kBlueCornerToCenter::flip).toList(),
        trajectory.splits(),
        trajectory.events());
  }
}
