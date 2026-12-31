package first.lib.auto;

import java.util.List;

import org.wpilib.tunable.Tunable;

import first.lib.tuning.TrackedTunables;

/**
 * The auto a dashboard has asked for, and the favorites it has saved.
 *
 * <p>Build one along with the robot. An opmode comes and goes, while these have to stay on the dashboard,
 * and they are saved on the robot so that a restart on the field does not lose the auto that was picked.
 *
 * <p>These are only requests. {@link AutoPlanner} decides what comes of them.
 *
 * <h2>What a dashboard writes, under {@code /Tunables} + the name given</h2>
 *
 * <ul>
 *   <li>{@code Plan} — the steps, the way {@link AutoCatalog#parse} reads them. One array, so the robot
 *       never sees an auto that is only half changed
 *   <li>{@code Side} — {@code Left} for the paths as they were drawn, or {@code Right} to mirror them
 *   <li>{@code Favorites} — autos to come back to. The dashboard decides what is in here, and the robot
 *       only keeps it, so that every laptop has the same ones
 * </ul>
 */
public final class AutoSelection {
  private final String m_name;
  private final List<String> m_defaultSteps;
  private final Tunable<String[]> m_steps;
  private final Tunable<String> m_side;

  /** The last steps that made an auto, or null if none have since the robot was switched on. */
  private List<String> m_lastAccepted = null;

  /**
   * @param name         what to publish under, such as {@code "Auto"}
   * @param defaultSteps the auto to run until a dashboard says otherwise
   */
  public AutoSelection(String name, List<String> defaultSteps) {
    m_name = name;
    m_defaultSteps = List.copyOf(defaultSteps);
    m_steps = TrackedTunables.addPersistentStringArray(
        name + "/Plan", defaultSteps.toArray(String[]::new), this::updateSaved);
    m_side = TrackedTunables.addPersistentString(name + "/Side", AutoSide.LEFT.label());
    TrackedTunables.addPersistentString(name + "/Favorites", "[]");
    updateSaved();
    // Until an opmode comes along that runs it.
    AutoPlanner.publish(this, AutoPlanner.State.UNSELECTED);
  }

  /** Lets go of an auto that matches the code, so that a new one in code can take over. */
  private void updateSaved() {
    TrackedTunables.setSaved(m_name + "/Plan", !steps().equals(m_defaultSteps));
  }

  String name() {
    return m_name;
  }

  List<String> steps() {
    return List.of(m_steps.get());
  }

  String side() {
    return m_side.get();
  }

  List<String> defaultSteps() {
    return m_defaultSteps;
  }

  List<String> lastAccepted() {
    return m_lastAccepted == null ? m_defaultSteps : m_lastAccepted;
  }

  void setLastAccepted(List<String> steps) {
    m_lastAccepted = List.copyOf(steps);
  }
}
