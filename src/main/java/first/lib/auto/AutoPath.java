package first.lib.auto;

import java.util.Comparator;
import java.util.List;

import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;

/**
 * A path drawn in Choreo, with the event markers on it.
 *
 * @param name       the name it has in Choreo, which is what an auto refers to it by
 * @param trajectory the path itself, for the blue alliance. Has no samples if it could not be read
 */
public record AutoPath(String name, Trajectory<SwerveSample> trajectory) {
  /** The same path on the other side of the field, as the drivers see it. */
  public AutoPath mirrored() {
    return new AutoPath(name, trajectory.mirrorY());
  }

  /** The markers, in the order the robot gets to them. */
  public List<EventMarker> markers() {
    return trajectory.events().stream()
        .sorted(Comparator.comparingDouble(marker -> marker.timestamp))
        .toList();
  }

  /** How long the path takes to drive. */
  public double seconds() {
    return trajectory.samples().isEmpty() ? 0.0 : trajectory.getTotalTime();
  }

  public boolean isUsable() {
    return !trajectory.samples().isEmpty();
  }

  /**
   * The name with spaces in it, for people.
   *
   * @param mirrored whether the path is being driven on the other side of the field from the one it was
   *                 drawn on, in which case left is right
   */
  public String label(boolean mirrored) {
    String spaced = name
        .replace('_', ' ')
        .replaceAll("(?<=[a-z0-9])(?=[A-Z])|(?<=[A-Z])(?=[A-Z][a-z])", " ");
    if (!mirrored) {
      return spaced;
    }

    return spaced
        .replaceAll("\\bLeft\\b", "\0")
        .replaceAll("\\bRight\\b", "Left")
        .replace("\0", "Right");
  }
}
