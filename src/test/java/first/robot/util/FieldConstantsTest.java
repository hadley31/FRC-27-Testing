package first.robot.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** Pins where a robot may be placed at the start of a match. */
class FieldConstantsTest {
  /** 158.6 in from the blue wall, with the origin in the middle of the field. */
  private static final double kLineX = FieldConstants.FIELD_LENGTH.in(Meters) / 2.0 - 4.028;

  /** Longer than it is wide, so that it matters which way it is turned. */
  private static boolean isOnLine(double distanceFromLine, Rotation2d heading) {
    return FieldConstants.isOnStartingLine(
        new Pose2d(kLineX + distanceFromLine, 1.0, heading), Meters.of(1.0), Meters.of(0.6));
  }

  @Test
  void theBumpersHaveToOverlapTheStartingLine() {
    for (int side : new int[] {-1, 1}) {
      assertTrue(isOnLine(side * 0.49, Rotation2d.ZERO));
      assertFalse(isOnLine(side * 0.51, Rotation2d.ZERO));
      assertTrue(isOnLine(side * 0.29, Rotation2d.CCW_90DEG));
      assertFalse(isOnLine(side * 0.31, Rotation2d.CCW_90DEG));
    }
  }
}
