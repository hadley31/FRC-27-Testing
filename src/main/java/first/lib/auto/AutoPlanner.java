package first.lib.auto;

import java.util.List;
import java.util.Optional;
import java.util.stream.Stream;

import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.units.measure.Time;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Turns what a dashboard asked for into an auto the robot can drive, and tells the dashboard what there is
 * to ask for.
 *
 * <p>Belongs to an opmode. Call {@link #poll()} while the robot is disabled, and only then: that is what
 * keeps an auto from changing while it runs.
 *
 * <p>Steps that do not make an auto are turned down as a whole. The robot keeps the last auto that did, or
 * after a restart the one in code, and raises an alert.
 *
 * <h2>What the robot publishes, under {@code /AdvantageKit/RealOutputs} + the selection's name</h2>
 *
 * <ul>
 *   <li>{@code State} — one of {@link State}
 *   <li>{@code Catalog} — everything there is to build an auto from, as JSON. See {@link AutoCatalogJson}
 *   <li>{@code Accepted} and {@code RejectionReason} — what came of the last request
 *   <li>{@code ActivePlan} and {@code ActiveSide} — the auto that will run, whatever was asked for
 *   <li>{@code CurrentStep} — how many steps are finished, while it runs. See {@link AutoRunner}
 * </ul>
 */
public final class AutoPlanner implements AutoCloseable {
  /** Whether a dashboard can change the auto right now. */
  public enum State {
    /** Some other opmode is selected, so none of this will run. */
    UNSELECTED("Unselected"),
    EDITABLE("Editable"),
    /** The robot is enabled. Changes wait until it is disabled again. */
    RUNNING("Running");

    private final String m_label;

    State(String label) {
      m_label = label;
    }
  }

  /** What the answer depends on. Nothing is worked out again until some of it changes. */
  private record Request(List<String> steps, String side, Optional<Alliance> alliance) {
  }

  private final AutoSelection m_selection;
  private final AutoCatalog m_catalog;
  private final List<AutoPreset> m_presets;
  private final Time m_autoLength;
  private final List<String> m_problems;
  private final Alert m_rejectedAlert;
  private final Alert m_problemAlert;

  private Request m_request = null;
  private AutoSide m_side = AutoSide.LEFT;
  private AutoPlan m_plan = new AutoPlan(List.of());

  /**
   * @param selection  what the dashboard writes to
   * @param catalog    what an auto can be made of
   * @param presets    autos to offer that ship with the code
   * @param autoLength how long the robot has
   */
  public AutoPlanner(
      AutoSelection selection, AutoCatalog catalog, List<AutoPreset> presets, Time autoLength) {
    m_selection = selection;
    m_catalog = catalog;
    m_presets = presets;
    m_autoLength = autoLength;
    m_rejectedAlert = new Alert(selection.name() + ": rejected", "", Level.HIGH);
    m_problemAlert = new Alert(selection.name() + ": problems", "", Level.MEDIUM);

    // A preset comes from code, so one that is broken is for whoever wrote it to hear about.
    m_problems = Stream.concat(
        catalog.problems().stream(),
        presets.stream().flatMap(preset -> {
          String rejection = catalog.parse(preset.steps()).rejection();
          return rejection.isEmpty()
              ? Stream.empty()
              : Stream.of("Preset '" + preset.name() + "' does not work. " + rejection);
        })).toList();
    m_problemAlert.setText("Auto paths: " + String.join(". ", m_problems));
    m_problemAlert.set(!m_problems.isEmpty());
  }

  /** Works out the auto again if the request has changed. Call every loop while disabled. */
  public void poll() {
    publish(m_selection, State.EDITABLE);

    Request request = new Request(m_selection.steps(), m_selection.side(), MatchState.getAlliance());
    if (request.equals(m_request)) {
      return;
    }
    m_request = request;

    Optional<AutoSide> side = AutoSide.fromLabel(request.side());
    side.ifPresent(accepted -> m_side = accepted);

    AutoCatalog.Result result = m_catalog.parse(request.steps());
    String rejection = side.isEmpty()
        ? "The side has to be Left or Right, not '" + request.side() + "'"
        : result.rejection();
    List<String> steps = rejection.isEmpty() ? request.steps() : fallback();

    if (rejection.isEmpty()) {
      m_selection.setLastAccepted(steps);
    }
    AutoPlan drawn = m_catalog.parse(steps).plan().orElseThrow();
    m_plan = m_side == AutoSide.RIGHT ? drawn.mirrored() : drawn;

    m_rejectedAlert.setText(
        "The auto that was picked cannot run, so a different one will. " + rejection);
    m_rejectedAlert.set(!rejection.isEmpty());
    log("Accepted", rejection.isEmpty());
    log("RejectionReason", rejection);
    Logger.recordOutput(m_selection.name() + "/ActivePlan", steps.toArray(String[]::new));
    log("ActiveSide", m_side.label());
    log("Catalog", AutoCatalogJson.write(
        m_catalog, m_presets, m_problems, m_side, request.alliance(), m_autoLength));
  }

  /** What to run in place of steps that do not make an auto. */
  private List<String> fallback() {
    for (List<String> steps : List.of(m_selection.lastAccepted(), m_selection.defaultSteps())) {
      if (m_catalog.parse(steps).plan().isPresent()) {
        return steps;
      }
    }
    // Even the one in code has stopped working. The alert about the problems says why.
    return List.of();
  }

  /** The auto to run. Calling this says that it is about to. */
  public AutoPlan start() {
    if (m_request == null) {
      // The robot was enabled without having been disabled first, as it is when it restarts mid-match.
      poll();
    }
    publish(m_selection, State.RUNNING);
    return m_plan;
  }

  @Override
  public void close() {
    publish(m_selection, State.UNSELECTED);
    m_rejectedAlert.close();
    m_problemAlert.close();
  }

  static void publish(AutoSelection selection, State state) {
    Logger.recordOutput(selection.name() + "/State", state.m_label);
  }

  private void log(String key, String value) {
    Logger.recordOutput(m_selection.name() + "/" + key, value);
  }

  private void log(String key, boolean value) {
    Logger.recordOutput(m_selection.name() + "/" + key, value);
  }
}
