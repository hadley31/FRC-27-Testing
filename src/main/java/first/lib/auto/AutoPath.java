package first.lib.auto;

import java.util.Comparator;
import java.util.List;
import java.util.Optional;

import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import first.lib.util.ChoreoCoordinates;

/**
 * A path drawn in Choreo, with the event markers on it.
 *
 * @param name         the name it has in Choreo, which is what an auto refers to it by
 * @param trajectory   the path itself, for the blue alliance. Has no samples if it could not be read
 * @param isMirrorable whether it works on the other side of the field too. If not, it is only ever driven
 *                     where it was drawn
 */
public record AutoPath(String name, Trajectory<SwerveSample> trajectory, boolean isMirrorable) {
  /**
   * What to call a marker, anywhere on a path, to say that the path cannot be mirrored. For one that goes
   * to something only one side of the field has, such as the depot.
   *
   * <p>A marker because Choreo has nowhere else to put this. It drops anything it does not know from a file
   * when it saves it.
   */
  public static final String kNoMirrorMarker = "No Mirror";

  /** A path that starts closer than this to the middle of the field is on neither side yet. */
  private static final double kMiddleMeters = 0.5;

  static {
    // Here because every path the robot drives is one of these, however it was made.
    ChoreoCoordinates.setUpFlipping();
  }

  /** The same path on the other side of the field, as the drivers see it. */
  public AutoPath mirrored() {
    return new AutoPath(name, trajectory.mirrorY(), isMirrorable);
  }

  /**
   * The only side this can be driven on, or empty if it can be mirrored.
   *
   * <p>That is the side it starts on, as it has to follow a path that ends there. One that starts in the
   * middle is on the side it leads to.
   */
  public Optional<AutoSide> onlySide() {
    if (isMirrorable) {
      return Optional.empty();
    }
    double startY = trajectory.samples().getFirst().y;
    return Optional.of(AutoSide.at(
        Math.abs(startY) > kMiddleMeters ? startY : trajectory.samples().getLast().y));
  }

  /** This path as an auto on one side of the field drives it, or empty if it cannot be driven there. */
  public Optional<AutoPath> on(AutoSide side) {
    if (isMirrorable) {
      return Optional.of(side == AutoSide.RIGHT ? mirrored() : this);
    }
    return onlySide().filter(side::equals).map(only -> this);
  }

  /** What the robot does along the way, in the order it gets there. */
  public List<EventMarker> markers() {
    return trajectory.events().stream()
        .filter(marker -> !marker.event.equals(kNoMirrorMarker))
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
   * The name with spaces in it, for people. If the path is mirrored for this side, left is right.
   */
  public String label(AutoSide side) {
    String spaced = name
        .replace('_', ' ')
        .replaceAll("(?<=[a-z0-9])(?=[A-Z])|(?<=[A-Z])(?=[A-Z][a-z])", " ");
    if (side == AutoSide.LEFT || !isMirrorable) {
      return spaced;
    }

    return spaced
        .replaceAll("\\bLeft\\b", "\0")
        .replaceAll("\\bRight\\b", "Left")
        .replace("\0", "Right");
  }
}
