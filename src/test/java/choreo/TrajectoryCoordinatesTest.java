package choreo;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;

/**
 * Pins the move from the coordinates Choreo saves, measured from the blue corner, to the ones the
 * robot uses, measured from the center of the field.
 */
class TrajectoryCoordinatesTest {
  private static final double kEpsilon = 1e-9;

  /** Half of the 16.541 m by 8.0692 m field that Choreo draws. */
  private static final double kHalfLength = 8.2705;
  private static final double kHalfWidth = 4.0346;

  /** One metre from the blue wall, two from the blue corner's side, driving at the red wall. */
  private static final String kSaved = """
      {"name": "Test", "version": %d, "events": [], "trajectory": {
        "sampleType": "Swerve", "splits": [0], "samples": [
          {"t": 0, "x": 1, "y": 2, "heading": 0, "vx": 3, "vy": 0.5, "omega": 0.25,
           "ax": 1, "ay": -1, "alpha": 0.75, "fx": [1, 2, 3, 4], "fy": [5, 6, 7, 8]}]}}
      """.formatted(choreo.util.TrajSchemaVersion.TRAJ_SCHEMA_VERSION);

  @BeforeAll
  static void initializeHal() {
    HAL.initialize();
  }

  private static SwerveSample load() {
    @SuppressWarnings("unchecked")
    var trajectory = (Trajectory<SwerveSample>) Choreo.loadTrajectoryString(kSaved);
    return trajectory.samples().get(0);
  }

  @Test
  void aSavedPathIsMeasuredFromTheCenterOnceLoaded() {
    SwerveSample sample = load();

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
    SwerveSample blue = load();
    SwerveSample red = blue.flipped();

    assertEquals(-blue.x, red.x, kEpsilon);
    assertEquals(-blue.y, red.y, kEpsilon);
    assertEquals(1.0, red.getPose().getRotation().getCos(), kEpsilon, "facing the blue wall");
    assertEquals(3.0, red.vx, kEpsilon);
  }

  /**
   * Catches a path saved by a Choreo that measures from the center already. Converting that one again
   * would put it back where it is without any conversion, which is mostly off the field.
   */
  @Test
  void everyDeployedPathStaysOnTheField() {
    for (String name : Choreo.availableTrajectories()) {
      var trajectory = Choreo.<SwerveSample>loadTrajectory(name);
      assertTrue(trajectory.isPresent(), name + " could not be loaded");

      for (SwerveSample sample : trajectory.get().samples()) {
        assertTrue(
            Math.abs(sample.x) <= kHalfLength && Math.abs(sample.y) <= kHalfWidth,
            "%s leaves the field at %.2f s, at (%.2f, %.2f)"
                .formatted(name, sample.t, sample.x, sample.y));
      }
    }
  }
}
