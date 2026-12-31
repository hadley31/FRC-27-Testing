package first.lib.auto;

import static org.wpilib.units.Units.Seconds;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Optional;
import java.util.SequencedMap;
import java.util.Set;
import java.util.function.Predicate;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Time;

import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import first.lib.auto.AutoPaths.LoadedPath;

/**
 * Everything an auto can be put together from: the paths there are, which of them can follow which, and
 * what the robot can do besides drive.
 *
 * <p>One path can follow another if it starts where the other one ends, going as fast as the other one
 * ends. That is measured from the paths themselves, so a path drawn in Choreo is offered wherever it fits
 * without anybody having to say so. In Choreo, ends that are meant to meet should use the same named pose.
 *
 * <p>All of it is measured on the paths as they were drawn. Both alliances and both sides of the field get
 * the same path moved as a whole, so what meets once meets everywhere.
 */
public final class AutoCatalog {
  // How well the end of one path has to match the start of the next.
  private static final double kMaxGapMeters = 0.1;
  private static final double kMaxTurnDegrees = 5.0;
  private static final double kMaxVelocityStepMetersPerSecond = 0.5;
  private static final double kMaxTurnRateStepDegreesPerSecond = 45.0;

  /** Below this the robot counts as standing still. */
  private static final double kAtRestMetersPerSecond = 0.05;

  /** A step with a number of seconds after it, such as {@code Shoot(3.5)}. */
  private static final Pattern kTimedStep = Pattern.compile("(.+?)\\s*\\(\\s*(\\d+(?:\\.\\d+)?)\\s*\\)");

  /**
   * What came of reading a list of steps.
   *
   * @param plan      the auto, if the steps make one
   * @param rejection why they do not, or empty if they do
   */
  public record Result(Optional<AutoPlan> plan, String rejection) {
    private static Result rejected(String reason) {
      return new Result(Optional.empty(), reason);
    }
  }

  private final SequencedMap<String, AutoPath> m_paths = new LinkedHashMap<>();
  private final SequencedMap<String, AutoAction> m_actions = new LinkedHashMap<>();
  private final Predicate<Pose2d> m_mayStartAt;
  private final List<String> m_problems = new ArrayList<>();

  /**
   * Builds the catalog from the paths in the deploy directory.
   *
   * @param actions    what a marker can ask for. {@link AutoAction#kWait} is always there as well
   * @param mayStartAt whether the rules let the robot be placed here at the start of a match, given a pose
   *                   on the blue side
   */
  public static AutoCatalog load(List<AutoAction> actions, Predicate<Pose2d> mayStartAt) {
    return new AutoCatalog(AutoPaths.loadAll(), actions, mayStartAt);
  }

  AutoCatalog(List<LoadedPath> paths, List<AutoAction> actions, Predicate<Pose2d> mayStartAt) {
    m_mayStartAt = mayStartAt;
    actions.forEach(this::addAction);
    addAction(AutoAction.kWait);
    paths.forEach(this::addPath);
    addUnreachablePaths();
  }

  private void addAction(AutoAction action) {
    if (m_actions.putIfAbsent(action.name(), action) != null) {
      throw new IllegalArgumentException("Two auto actions are called '" + action.name() + "'");
    }
  }

  private void addPath(LoadedPath loaded) {
    AutoPath path = loaded.path();

    if (!path.isUsable()) {
      m_problems.add("'" + path.name() + "' could not be read, or was never generated in Choreo");
      return;
    }
    if (m_actions.containsKey(path.name())) {
      m_problems.add("'" + path.name() + "' is also the name of an action, so the path is left out");
      return;
    }
    if (loaded.untimedMarkers() > 0) {
      m_problems.add("'" + path.name() + "' has a marker without a time. Generate it again in Choreo");
    }
    for (EventMarker marker : path.markers()) {
      if (!m_actions.containsKey(marker.event)) {
        m_problems.add("'" + path.name() + "' has a marker called '" + marker.event
            + "', which is not an action. There are: " + String.join(", ", m_actions.keySet()));
      }
    }

    m_paths.put(path.name(), path);
  }

  /** A path that nobody can ever pick is usually two ends that were meant to meet and do not. */
  private void addUnreachablePaths() {
    Set<AutoPath> reached = new LinkedHashSet<>(openers());
    Deque<AutoPath> queue = new ArrayDeque<>(reached);
    while (!queue.isEmpty()) {
      for (AutoPath next : successors(queue.poll())) {
        if (reached.add(next)) {
          queue.add(next);
        }
      }
    }

    for (AutoPath path : m_paths.values()) {
      if (!reached.contains(path)) {
        m_problems.add("'" + path.name() + "' cannot be used: it does not start at rest on the starting"
            + " line, and no path that can be used ends where it starts");
      }
    }
  }

  public List<AutoPath> paths() {
    return List.copyOf(m_paths.values());
  }

  public List<AutoAction> actions() {
    return List.copyOf(m_actions.values());
  }

  public Optional<AutoAction> action(String name) {
    return Optional.ofNullable(m_actions.get(name));
  }

  /** What is wrong with the paths, in words for whoever drew them. Empty if nothing is. */
  public List<String> problems() {
    return List.copyOf(m_problems);
  }

  /** The paths an auto can start with. */
  public List<AutoPath> openers() {
    return m_paths.values().stream().filter(this::canOpen).toList();
  }

  /** The paths that can be driven straight after another. */
  public List<AutoPath> successors(AutoPath path) {
    return m_paths.values().stream().filter(next -> canFollow(path, next)).toList();
  }

  private boolean canOpen(AutoPath path) {
    SwerveSample start = path.trajectory().samples().getFirst();
    return Math.hypot(start.vx, start.vy) < kAtRestMetersPerSecond && m_mayStartAt.test(start.getPose());
  }

  private static boolean canFollow(AutoPath path, AutoPath next) {
    SwerveSample end = path.trajectory().samples().getLast();
    SwerveSample start = next.trajectory().samples().getFirst();
    ChassisVelocities endVelocity = end.getChassisVelocities();
    ChassisVelocities startVelocity = start.getChassisVelocities();

    double gapMeters = end.getPose().getTranslation().getDistance(start.getPose().getTranslation());
    double turnDegrees = end.getPose().getRotation().minus(start.getPose().getRotation()).getDegrees();
    double turnRateStep = Math.toDegrees(endVelocity.omega - startVelocity.omega);

    return gapMeters <= kMaxGapMeters
        && Math.abs(turnDegrees) <= kMaxTurnDegrees
        && Math.abs(endVelocity.vx - startVelocity.vx) <= kMaxVelocityStepMetersPerSecond
        && Math.abs(endVelocity.vy - startVelocity.vy) <= kMaxVelocityStepMetersPerSecond
        && Math.abs(turnRateStep) <= kMaxTurnRateStepDegreesPerSecond;
  }

  /**
   * Reads a list of steps, and checks that the robot could drive it.
   *
   * <p>A step is the name of a path or of an awaited action. It can have a number of seconds after it, as
   * in {@code Wait(1.5)} or {@code LeftTrenchFuelBumpShoot(3)}. That replaces the time limit of the action,
   * or of the awaited actions on the path.
   *
   * @return the auto, or why there is none. No steps at all is an auto that does nothing.
   */
  public Result parse(List<String> steps) {
    List<AutoPlan.Step> parsed = new ArrayList<>();
    AutoPath lastPath = null;

    for (int i = 0; i < steps.size(); i++) {
      String where = "Step " + (i + 1) + ": ";
      String name = steps.get(i).strip();
      Optional<Time> timeLimit = Optional.empty();

      // Only taken apart if it has to be, as a path can have brackets in its name.
      Matcher timed = kTimedStep.matcher(name);
      if (!isKnown(name) && timed.matches()) {
        name = timed.group(1);
        timeLimit = Optional.of(Seconds.of(Double.parseDouble(timed.group(2))));

        if (timeLimit.get().in(Seconds) <= 0.0) {
          return Result.rejected(where + "the time has to be more than 0 seconds");
        }
      }

      if (m_actions.containsKey(name)) {
        AutoAction action = m_actions.get(name);
        if (!action.isAwaited()) {
          return Result.rejected(where + "'" + name + "' only works as a marker on a path");
        }
        parsed.add(new AutoPlan.Step.Perform(action, timeLimit.orElse(action.timeLimit().get())));
        continue;
      }

      AutoPath path = m_paths.get(name);
      if (path == null) {
        return Result.rejected(where + "there is no path or action called '" + name + "'");
      }
      if (lastPath == null && !canOpen(path)) {
        return Result.rejected(where + "'" + name + "' cannot be the first path, as the robot cannot be"
            + " placed where it starts");
      }
      if (lastPath != null && !canFollow(lastPath, path)) {
        return Result.rejected(
            where + "'" + name + "' does not start where '" + lastPath.name() + "' ends");
      }
      parsed.add(new AutoPlan.Step.Drive(path, timeLimit));
      lastPath = path;
    }

    return new Result(Optional.of(new AutoPlan(List.copyOf(parsed))), "");
  }

  private boolean isKnown(String name) {
    return m_actions.containsKey(name) || m_paths.containsKey(name);
  }
}
