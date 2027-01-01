package first.lib.auto;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.Function;
import java.util.stream.Collectors;
import java.util.stream.Stream;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Time;

import choreo.commands3.AutoFactory;
import choreo.trajectory.EventMarker;

/**
 * Drives paths and does what their markers ask for.
 *
 * <p>The methods that take a {@link Coroutine} are for the body of the command that is the auto, which has
 * to have {@link #kAutoPriority}. {@link #poll()} has to be called every loop, before the scheduler runs.
 *
 * <h2>Why actions are not started from the auto's own command</h2>
 *
 * <p>A command that cannot get a mechanism it asks for is canceled along with everything above it, up to
 * the command nothing else started. If the auto itself started the actions, one of them asking for the
 * drivetrain in the middle of a path would end the auto. So each action is a command that nothing else
 * started, which means only the action is lost, and the auto outranks them all, which means the path is
 * never the one to lose. Commands can only be started that way from outside of any command, so the auto
 * leaves its requests for {@link #poll()}. An action starts one loop after its marker because of it.
 *
 * <h2>Why Choreo's own event bindings are not used</h2>
 *
 * <p>Choreo stops the clock its triggers go by as soon as a path ends, so a marker on the last waypoint,
 * where a shot belongs, now and then never goes off. It also raises an alert for every path without a marker
 * for every binding.
 */
public final class AutoRunner {
  /** The priority of the auto's command: above every action, so that no action can take it down. */
  public static final int kAutoPriority = Command.DEFAULT_PRIORITY + 1;

  private final AutoFactory m_factory;
  private final Map<String, AutoAction> m_actions;

  /** Commands to start on the next {@link #poll()}. */
  private final Deque<Command> m_requested = new ArrayDeque<>();

  /** Every command started so far, to be stopped at the end. */
  private final List<Command> m_started = new ArrayList<>();

  /**
   * @param factory follows the paths
   * @param actions what markers can ask for. {@link AutoAction#kWait} is always there as well
   */
  public AutoRunner(AutoFactory factory, List<AutoAction> actions) {
    m_factory = factory;
    m_actions = Stream.concat(actions.stream(), Stream.of(AutoAction.kWait))
        .collect(Collectors.toMap(AutoAction::name, Function.identity()));
  }

  /** Starts the actions that have been asked for since the last call. */
  public void poll() {
    while (!m_requested.isEmpty()) {
      Command command = m_requested.poll();
      if (Scheduler.getDefault().schedule(command).successful()) {
        m_started.add(command);
      } else {
        DriverStationErrors.reportWarning(
            "'" + command.name() + "' was left out of the auto, as something more important was using a"
                + " mechanism it needs",
            false);
      }
    }
  }

  /** Stops every action. They would otherwise carry on into the next run of the same opmode. */
  public void stop() {
    m_requested.clear();
    m_started.forEach(Scheduler.getDefault()::cancel);
    m_started.clear();
  }

  /** Does a whole auto. */
  public void run(Coroutine coroutine, AutoPlan plan) {
    if (plan.firstPath().isPresent()) {
      placeAtStartOf(coroutine, plan.firstPath().get());
    }

    for (int i = 0; i < plan.steps().size(); i++) {
      Logger.recordOutput("Auto/CurrentStep", i);
      switch (plan.steps().get(i)) {
        case AutoPlan.Step.Drive drive -> follow(coroutine, drive.path(), drive.timeLimit());
        case AutoPlan.Step.Stationary perform -> perform(coroutine, perform.action(), perform.timeLimit());
      }
    }
    Logger.recordOutput("Auto/CurrentStep", plan.steps().size());
  }

  /** Takes the robot to be at the start of a path, where it should have been placed by hand. */
  public void placeAtStartOf(Coroutine coroutine, AutoPath path) {
    waitForAlliance(coroutine);
    coroutine.await(m_factory.resetOdometry(path.trajectory()));
  }

  /**
   * Drives a path, starting each marker's action when the robot gets to it. Comes back once the path is
   * finished and so is every awaited action on it.
   *
   * @param timeLimit how long to wait for each awaited action, in place of the action's own limit
   */
  public void follow(Coroutine coroutine, AutoPath path, Optional<Time> timeLimit) {
    waitForAlliance(coroutine);

    Command drive = m_factory.trajectoryCmd(path.trajectory());
    Timer timer = new Timer();
    timer.start();
    coroutine.fork(drive);

    Deque<EventMarker> markers = new ArrayDeque<>(path.markers());
    List<Command> awaited = new ArrayList<>();
    while (coroutine.scheduler().isRunning(drive)) {
      startUpTo(timer.get(), markers, timeLimit, awaited);
      coroutine.yield();
    }
    // The path is over by the loop that would have reached a marker at its very end.
    startUpTo(Double.POSITIVE_INFINITY, markers, timeLimit, awaited);

    coroutine.waitUntil(() -> awaited.stream().noneMatch(this::isPending));
  }

  /** Does one thing where the robot stands, and comes back once it is over. */
  public void perform(Coroutine coroutine, AutoAction action, Time timeLimit) {
    Command command = request(action, Optional.of(timeLimit));
    coroutine.waitUntil(() -> !isPending(command));
  }

  private void startUpTo(
      double seconds, Deque<EventMarker> markers, Optional<Time> timeLimit, List<Command> awaited) {
    while (!markers.isEmpty() && markers.peek().timestamp <= seconds) {
      start(markers.poll(), timeLimit, awaited);
    }
  }

  private void start(EventMarker marker, Optional<Time> timeLimit, List<Command> awaited) {
    AutoAction action = m_actions.get(marker.event);
    if (action == null) {
      // The catalog has already raised an alert about it.
      return;
    }

    Command command = request(action, action.isAwaited() ? timeLimit.or(action::timeLimit) : Optional.empty());
    if (action.isAwaited()) {
      awaited.add(command);
    }
  }

  private Command request(AutoAction action, Optional<Time> timeLimit) {
    Command command = action.command().get();
    if (timeLimit.isPresent()) {
      command = command.withTimeout(timeLimit.get());
    }

    m_requested.add(command);
    return command;
  }

  private boolean isPending(Command command) {
    return m_requested.contains(command) || Scheduler.getDefault().isScheduledOrRunning(command);
  }

  /** Which way round the field is has to be known before a path can be driven on it. */
  private static void waitForAlliance(Coroutine coroutine) {
    if (MatchState.getAlliance().isEmpty()) {
      DriverStationErrors.reportWarning("The auto is waiting to be told which alliance it is on", false);
      coroutine.waitUntil(() -> MatchState.getAlliance().isPresent());
    }
  }
}
