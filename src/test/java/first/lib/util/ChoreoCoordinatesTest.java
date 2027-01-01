package first.lib.util;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import first.lib.auto.AutoPath;
import first.lib.auto.AutoPaths;

/**
 * Pins the move from the coordinates Choreo saves, measured from the blue corner, to the ones the
 * robot uses, measured from the center of the field.
 */
class ChoreoCoordinatesTest {
  private static final double kEpsilon = 1e-9;

  /** Half of the 16.541 m by 8.0692 m field that Choreo draws. */
  private static final double kHalfLength = 8.2705;
  private static final double kHalfWidth = 4.0346;

  /** One metre from the blue wall, two from the blue corner's side, driving at the red wall. */
  private static final Trajectory<SwerveSample> kSaved = new Trajectory<>(
      "Test",
      List.of(new SwerveSample(
          0.0, 1.0, 2.0, 0.0, 3.0, 0.5, 0.25, 1.0, -1.0, 0.75,
          new double[] {1, 2, 3, 4}, new double[] {5, 6, 7, 8})),
      List.of(0),
      List.of());

  @BeforeAll
  static void initializeHal() {
    HAL.initialize();
  }

  private static AutoPath load() {
    return new AutoPath("Test", ChoreoCoordinates.fromBlueCorner(kSaved), true);
  }

  private static SwerveSample onlySample(Trajectory<SwerveSample> trajectory) {
    return trajectory.samples().getFirst();
  }

  @Test
  void aSavedPathIsMeasuredFromTheCenterOnceLoaded() {
    SwerveSample sample = onlySample(load().trajectory());

    assertEquals(kHalfLength - 1.0, sample.x, kEpsilon);
    assertEquals(kHalfWidth - 2.0, sample.y, kEpsilon);
    assertEquals(-1.0, sample.getPose().getRotation().getCos(), kEpsilon, "still facing the red wall");

    // Everything with a direction turns with the axes, and everything about the robot's own spin does not.
    assertEquals(-3.0, sample.vx, kEpsilon);
    assertEquals(-0.5, sample.vy, kEpsilon);
    assertEquals(0.25, sample.omega, kEpsilon);
    assertEquals(-1.0, sample.ax, kEpsilon);
    assertEquals(1.0, sample.ay, kEpsilon);
    assertEquals(0.75, sample.alpha, kEpsilon);
    assertArrayEquals(new double[] {-1, -2, -3, -4}, sample.moduleForcesX(), kEpsilon);
    assertArrayEquals(new double[] {-5, -6, -7, -8}, sample.moduleForcesY(), kEpsilon);
  }

  @Test
  void theRedVersionOfAPathIsTurnedAroundTheCenterOfTheField() {
    SwerveSample blue = onlySample(load().trajectory());
    SwerveSample red = onlySample(load().trajectory().flipped());

    assertEquals(-blue.x, red.x, kEpsilon);
    assertEquals(-blue.y, red.y, kEpsilon);
    assertEquals(1.0, red.getPose().getRotation().getCos(), kEpsilon, "facing the blue wall");
    assertEquals(3.0, red.vx, kEpsilon);
  }

  @Test
  void theMirroredVersionOfAPathIsOnTheOtherSideOfTheMiddle() {
    SwerveSample left = onlySample(load().trajectory());
    SwerveSample right = onlySample(load().mirrored().trajectory());

    assertEquals(left.x, right.x, kEpsilon);
    assertEquals(-left.y, right.y, kEpsilon);
    assertEquals(-left.vy, right.vy, kEpsilon);
  }

  /**
   * Catches a path saved by a Choreo that measures from the center already. Converting that one again
   * would put it back where it is without any conversion, which is mostly off the field.
   */
  @Test
  void everyDeployedPathStaysOnTheField() {
    for (String name : Choreo.availableTrajectories()) {
      AutoPath path = AutoPaths.load(name);
      assertTrue(path.isUsable(), name + " could not be loaded");

      for (SwerveSample sample : path.trajectory().samples()) {
        assertTrue(
            Math.abs(sample.x) <= kHalfLength && Math.abs(sample.y) <= kHalfWidth,
            "%s leaves the field at %.2f s, at (%.2f, %.2f)"
                .formatted(name, sample.t, sample.x, sample.y));
      }
    }
  }
}
