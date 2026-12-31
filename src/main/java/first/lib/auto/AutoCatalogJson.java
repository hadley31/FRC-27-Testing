package first.lib.auto;

import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.units.measure.Time;

import com.google.gson.Gson;

import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;

/**
 * An {@link AutoCatalog} as a dashboard reads it.
 *
 * <p>Positions and labels are for the side and the alliance the robot is on at the moment, so a dashboard
 * can draw and list everything as it comes without knowing how the field is laid out. A path that this side
 * does not have is where it was drawn.
 */
final class AutoCatalogJson {
  /** How far apart in time the points of a path are. Plenty for a line on a small picture of the field. */
  private static final double kSecondsPerPoint = 0.08;

  private static final Gson kGson = new Gson();

  /**
   * @param autoSeconds how long the robot has
   * @param paths       every path that can be used
   * @param actions     what can be a step of its own
   * @param problems    what is wrong with the paths, in words
   */
  private record Catalog(
      String side, double autoSeconds, List<Path> paths, List<Action> actions, List<AutoPreset> presets,
      List<String> problems) {
  }

  /**
   * @param id       what a step is called
   * @param label    what to show for it
   * @param opens    whether it can be the first path
   * @param next     the ids of the paths that can come straight after it, if they are on the same side
   * @param onlySide the one side this can be driven on, or null if it can be mirrored
   * @param points   {@code [x, y, heading]}, in meters and radians
   */
  private record Path(
      String id, String label, double seconds, boolean opens, List<String> next, String onlySide,
      List<Marker> markers, List<double[]> points) {
  }

  /**
   * @param at    when the robot gets to it, in seconds
   * @param known whether it is something the robot can do
   * @param waits how long the robot waits for it unless told otherwise, or null if it does not
   */
  private record Marker(String action, double at, boolean known, Double waits, double x, double y) {
  }

  /** @param seconds how long it takes unless told otherwise */
  private record Action(String id, double seconds) {
  }

  private AutoCatalogJson() {
  }

  static String write(
      AutoCatalog catalog, List<AutoPreset> presets, List<String> problems, AutoSide side,
      Optional<Alliance> alliance, Time autoLength) {
    boolean red = alliance.equals(Optional.of(Alliance.RED));

    return kGson.toJson(new Catalog(
        side.label(),
        autoLength.in(Seconds),
        catalog.paths().stream().map(path -> describe(catalog, path, side, red)).toList(),
        catalog.actions().stream()
            .filter(AutoAction::isAwaited)
            .map(action -> new Action(action.name(), action.timeLimit().get().in(Seconds)))
            .toList(),
        presets,
        problems));
  }

  private static Path describe(AutoCatalog catalog, AutoPath path, AutoSide side, boolean red) {
    Trajectory<SwerveSample> onBlue = path.on(side).orElse(path).trajectory();
    Trajectory<SwerveSample> driven = red ? onBlue.flipped() : onBlue;

    return new Path(
        path.name(),
        path.label(side),
        round(path.seconds()),
        catalog.openers().contains(path),
        catalog.successors(path).stream().map(AutoPath::name).toList(),
        path.onlySide().map(AutoSide::label).orElse(null),
        path.markers().stream().map(marker -> describe(catalog, marker, driven)).toList(),
        points(driven));
  }

  private static Marker describe(
      AutoCatalog catalog, EventMarker marker, Trajectory<SwerveSample> trajectory) {
    Optional<AutoAction> action = catalog.action(marker.event);
    Pose2d pose = trajectory.sampleAt(marker.timestamp, false).orElseThrow().getPose();

    return new Marker(
        marker.event,
        round(marker.timestamp),
        action.isPresent(),
        action.flatMap(AutoAction::timeLimit).map(limit -> limit.in(Seconds)).orElse(null),
        round(pose.getX()),
        round(pose.getY()));
  }

  private static List<double[]> points(Trajectory<SwerveSample> trajectory) {
    List<double[]> points = new ArrayList<>();
    double nextTime = Double.NEGATIVE_INFINITY;
    SwerveSample last = trajectory.samples().getLast();

    for (SwerveSample sample : trajectory.samples()) {
      if (sample.t >= nextTime || sample == last) {
        points.add(new double[] {round(sample.x), round(sample.y), round(sample.heading)});
        nextTime = sample.t + kSecondsPerPoint;
      }
    }
    return points;
  }

  /** To the nearest centimeter, which keeps the message to a sensible size. */
  private static double round(double value) {
    return Math.round(value * 100.0) / 100.0;
  }
}
