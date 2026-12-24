package first.robot.util;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.littletonrobotics.junction.Logger;
import org.wpilib.tunable.Tunable;
import org.wpilib.units.measure.Time;

import first.lib.tuning.TrackedTunables;

/**
 * A {@link ShotProfile} a dashboard can edit while the robot is running.
 *
 * <p>The shot tables are the one part of the shooter that can only be found empirically, and the loop
 * of "guess a number, redeploy, shoot one ball, guess again" is what makes finding them slow. This
 * publishes the table as four columns a dashboard can plot and drag — one shared range axis and one
 * value per curve — and folds accepted edits into the live profile within a cycle.
 *
 * <h2>How an edit reaches the solver</h2>
 *
 * <p>{@link #profile} hands out one {@link ShotProfile} that never changes identity: edits rewrite the
 * three interpolating maps inside it in place. So {@link ShotCalculationUtil} needs to know nothing
 * about any of this, callers may hold the profile in a field, and a command already mid-shot picks up a
 * new table on its next lookup.
 *
 * <h2>When the rebuild happens</h2>
 *
 * <p>When an edit is applied, which AdvantageKit does at the top of every cycle, before any user
 * code. No command can run against a table mid-rebuild, and every command in a cycle sees the same
 * table. Every edit that arrived together is applied before the first rebuild, so changing all four
 * columns at once is never seen half done.
 *
 * <h2>Safety</h2>
 *
 * <p>The columns default to the committed table, so a robot that has never seen a dashboard — or one
 * whose dashboard publishes nonsense — shoots exactly what is committed in {@link ShotProfile}. A
 * snapshot that fails {@link ShotProfileTable#validate} leaves the previous table in place and
 * publishes why. Because a persistent table survives a reboot, {@code IsDefault} is published
 * too: a tuned table is otherwise invisible, and the failure mode to design against is a robot
 * arriving at a match still carrying Thursday evening's experiment.
 *
 * <p>{@code AsJava} carries the live table as the Java literal that declares it. Pasting that into
 * {@link ShotProfile} and committing it is how a tuning session is supposed to end — see
 * {@link ShotProfileTable#toJava}.
 *
 * <h2>Published layout</h2>
 *
 * <p>The editable columns are tunables, so they sit under {@code /Tunables} + the name given, all
 * four arrays of equal length with one entry per range:
 *
 * <ul>
 *   <li>{@code DistancesFeet} — the shared range axis, strictly increasing
 *   <li>{@code TimeOfFlightSeconds}, {@code HoodAngleDegrees}, {@code FlywheelRpm} — one curve each
 * </ul>
 *
 * <p>The read-only diagnostics are AdvantageKit outputs, so they appear under
 * {@code /AdvantageKit/RealOutputs} + the same name: {@code Accepted}, {@code RejectionReason},
 * {@code IsDefault}, {@code AsJava}, and {@code Default/} + each column name, which is the committed
 * table a dashboard offers to restore.
 */
public final class TunableShotProfile {
  private final String m_name;
  private final ShotProfileTable m_competitionDefault;
  private final boolean m_persistent;
  private final List<String> m_columnNames = new ArrayList<>();
  private final Tunable<double[]> m_distances;
  private final Tunable<double[]> m_timeOfFlight;
  private final Tunable<double[]> m_hoodAngle;
  private final Tunable<double[]> m_flywheelVelocity;
  private final ShotProfile m_profile;

  private ShotProfileTable m_accepted;

  private TunableShotProfile(
      String name, Time actuationLatency, ShotProfileTable competitionDefault, boolean persistent) {
    m_name = name;
    m_competitionDefault = competitionDefault;
    m_persistent = persistent;
    m_accepted = competitionDefault;
    m_profile = competitionDefault.toProfile(actuationLatency);

    m_distances = column("DistancesFeet", competitionDefault.distanceColumn(), persistent);
    m_timeOfFlight =
        column("TimeOfFlightSeconds", competitionDefault.timeOfFlightColumn(), persistent);
    m_hoodAngle = column("HoodAngleDegrees", competitionDefault.hoodAngleColumn(), persistent);
    m_flywheelVelocity = column("FlywheelRpm", competitionDefault.flywheelColumn(), persistent);

    // Once here as well as on every edit, because a saved table is already in the columns.
    rebuild();
  }

  /**
   * Publishes one column, and the committed version of it as a read-only output.
   *
   * <p>A dashboard cannot otherwise offer "put it back how it shipped": the committed table lives only
   * in this robot's source, and a persistent tuned table hides it. Exposing it as data rather than as a
   * reset command keeps the robot free of write-only control topics — the dashboard restores it by
   * writing these values back through the same validation as any other edit.
   */
  private Tunable<double[]> column(String column, double[] committed, boolean persistent) {
    Logger.recordOutput(m_name + "/Default/" + column, committed);

    String name = m_name + "/" + column;
    m_columnNames.add(name);
    return TrackedTunables.addDoubleArray(name, committed, persistent, this::rebuild);
  }

  /**
   * A profile whose table resets to the committed one every boot.
   *
   * @param name the name to publish under, e.g. {@code "Tuning/ShotProfile/Scoring"}
   * @param actuationLatency the actuation latency, which is not tunable here — it describes mechanism
   *     lag rather than the range table, and nothing about it is easier to find by dragging a chart
   * @param competitionDefault the committed table
   */
  public static TunableShotProfile of(
      String name, Time actuationLatency, ShotProfileTable competitionDefault) {
    return new TunableShotProfile(name, actuationLatency, competitionDefault, false);
  }

  /**
   * A profile whose table is saved on the robot and restored at boot, so a tuning session survives the
   * reboots between matches.
   *
   * <p>This is what {@link TrackedTunables}'s notes mean by a value you would be annoyed to
   * re-enter: measured data, not a behaviour switch. Watch {@code IsDefault}, and export the result into
   * source rather than treating the robot's {@code networktables.json} as where the tuning lives.
   */
  public static TunableShotProfile persistent(
      String name, Time actuationLatency, ShotProfileTable competitionDefault) {
    return new TunableShotProfile(name, actuationLatency, competitionDefault, true);
  }

  /** The live profile. Safe to hold: edits rewrite its tables rather than replacing it. */
  public ShotProfile profile() {
    return m_profile;
  }

  /** The table currently in effect, which is the committed one until a dashboard edit is accepted. */
  public ShotProfileTable table() {
    return m_accepted;
  }

  /** Whether the live table still matches the one committed in source. */
  public boolean isDefault() {
    return m_accepted.equals(m_competitionDefault);
  }

  /** Discards any dashboard edits and republishes the committed table. */
  public void resetToDefault() {
    m_distances.set(m_competitionDefault.distanceColumn());
    m_timeOfFlight.set(m_competitionDefault.timeOfFlightColumn());
    m_hoodAngle.set(m_competitionDefault.hoodAngleColumn());
    m_flywheelVelocity.set(m_competitionDefault.flywheelColumn());
    // Only an edit from a dashboard rebuilds on its own.
    rebuild();
  }

  /**
   * Has the columns saved for as long as any of them differs from the committed table, and none of them
   * once they all match. Together, because a table saved in part would come back as some of the tuned
   * columns beside some of the committed ones.
   */
  private void updateSaved() {
    boolean differs = !Arrays.equals(m_distances.get(), m_competitionDefault.distanceColumn())
        || !Arrays.equals(m_timeOfFlight.get(), m_competitionDefault.timeOfFlightColumn())
        || !Arrays.equals(m_hoodAngle.get(), m_competitionDefault.hoodAngleColumn())
        || !Arrays.equals(m_flywheelVelocity.get(), m_competitionDefault.flywheelColumn());

    m_columnNames.forEach(name -> TrackedTunables.setSaved(name, differs));
  }

  /** Validates the columns as they stand, and takes them if they make a usable table. */
  private void rebuild() {
    if (m_persistent) {
      updateSaved();
    }

    var result = ShotProfileTable.validate(
        m_distances.get(),
        m_timeOfFlight.get(),
        m_hoodAngle.get(),
        m_flywheelVelocity.get());

    result.table().ifPresent(table -> {
      // One edit to four columns lands here four times, and only the first has anything to do.
      if (!table.equals(m_accepted)) {
        m_accepted = table;
        table.applyTo(m_profile);
        Logger.recordOutput(m_name + "/AsJava", table.toJava());
      }
    });

    Logger.recordOutput(m_name + "/Accepted", result.isAccepted());
    Logger.recordOutput(m_name + "/RejectionReason", result.rejection());
    Logger.recordOutput(m_name + "/IsDefault", isDefault());
  }
}
