package first.robot.util;

import static first.robot.util.ShotProfileTable.row;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Feet;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Seconds;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.units.measure.Time;

import first.lib.tuning.TunableServer;

/**
 * Exercises live tuning end to end over a real NetworkTables server, since the failure modes worth
 * testing are all about what arrives from a dashboard mid-edit.
 */
class TunableShotProfileTest {
  private static final Time kLatency = Seconds.of(0.03);

  private static final ShotProfileTable kDefaultTable = ShotProfileTable.of(
      row(10.0, 1.0, 5.0, 1000.0),
      row(20.0, 2.0, 15.0, 2000.0));

  private static final ShotProfileTable kEditedTable = ShotProfileTable.of(
      row(10.0, 1.0, 5.0, 3000.0),
      row(20.0, 2.0, 15.0, 4000.0));

  private static TunableServer s_server;

  @BeforeAll
  static void startServer() {
    s_server = new TunableServer();
  }

  @AfterAll
  static void stopServer() {
    s_server.close();
  }

  @BeforeEach
  void startFresh() {
    s_server.wipe();
  }

  /** A fresh tunable profile under its own name, so tests cannot see each other's topics. */
  private static TunableShotProfile tunable(String name) {
    return TunableShotProfile.of("TunableShotProfileTest/" + name, kLatency, kDefaultTable);
  }

  private static void publish(String name, ShotProfileTable table) {
    publish(name, table.distanceColumn(), table.timeOfFlightColumn(),
        table.hoodAngleColumn(), table.flywheelColumn());
  }

  private static void publish(
      String name, double[] distances, double[] flight, double[] hood, double[] flywheel) {
    String path = "/Tunables/TunableShotProfileTest/" + name;

    s_server.send(path + "/DistancesFeet", distances);
    s_server.send(path + "/TimeOfFlightSeconds", flight);
    s_server.send(path + "/HoodAngleDegrees", hood);
    s_server.send(path + "/FlywheelRpm", flywheel);
    s_server.update();
  }

  private static double flywheelAt(TunableShotProfile profile, double feet) {
    return profile.profile().flywheelVelocity().get(Feet.of(feet)).in(RPM);
  }

  @Test
  void aRobotThatHasNeverSeenADashboardUsesTheCommittedTable() {
    var tunable = tunable("Untouched");

    assertTrue(tunable.isDefault());
    assertEquals(kDefaultTable, tunable.table());
    assertEquals(1500.0, flywheelAt(tunable, 15.0), 1e-9);
    assertEquals(0.03, tunable.profile().actuationLatency().in(Seconds), 1e-12);
  }

  @Test
  void anEditedTableReachesTheLiveProfile() {
    var tunable = tunable("Edited");

    publish("Edited", kEditedTable);

    assertEquals(kEditedTable, tunable.table());
    assertEquals(3500.0, flywheelAt(tunable, 15.0), 1e-9);
    assertFalse(tunable.isDefault(), "a tuned table must be visible as such");
  }

  @Test
  void anEditIsVisibleThroughAProfileFetchedBeforehand() {
    // A command mid-shot is holding the profile from an earlier cycle. It has to pick up the edit, and
    // the profile it holds must stay the same object for that to work.
    var tunable = tunable("HeldProfile");
    var held = tunable.profile();
    var heldFlywheelCurve = held.flywheelVelocity();

    publish("HeldProfile", kEditedTable);

    assertSame(held, tunable.profile(), "editing the curves must not replace the profile object");
    assertEquals(3500.0, heldFlywheelCurve.get(Feet.of(15)).in(RPM), 1e-9);
  }

  @Test
  void theActuationLatencyIsTheOneItWasBuiltWith() {
    var tunable = tunable("Latency");

    publish("Latency", kEditedTable);

    assertEquals(0.03, tunable.profile().actuationLatency().in(Seconds), 1e-12,
        "editing the range table must not disturb the mechanism lag");
  }

  @Test
  void aRowAddedToOnlySomeColumnsIsIgnoredUntilTheRestCatchUp() {
    // What a dashboard mid-write looks like: NT makes no promise the four topics update together.
    // Rejecting the torn snapshot costs a cycle; using it would shoot a table nobody authored.
    var tunable = tunable("TornWrite");

    publish("TornWrite", kEditedTable);

    publish("TornWrite",
        new double[] {10.0, 15.0, 20.0},
        new double[] {1.0, 2.0},
        new double[] {5.0, 15.0},
        new double[] {3000.0, 4000.0});

    assertEquals(kEditedTable, tunable.table(), "the last good table must stay in effect");
    assertEquals(3500.0, flywheelAt(tunable, 15.0), 1e-9);
  }

  @Test
  void anUnusableTableLeavesTheLastGoodOneInEffect() {
    var tunable = tunable("Unusable");

    publish("Unusable",
        new double[] {10.0, Double.NaN},
        new double[] {1.0, 2.0},
        new double[] {5.0, 15.0},
        new double[] {3000.0, 4000.0});

    assertEquals(kDefaultTable, tunable.table());
    assertEquals(1500.0, flywheelAt(tunable, 15.0), 1e-9);
    assertTrue(tunable.isDefault());
  }

  @Test
  void addingAndRemovingRangesBothTakeEffect() {
    var tunable = tunable("Resized");

    var withExtraRange = ShotProfileTable.of(
        row(10.0, 1.0, 5.0, 1000.0),
        row(15.0, 1.0, 5.0, 1900.0),
        row(20.0, 2.0, 15.0, 2000.0));

    publish("Resized", withExtraRange);
    assertEquals(1900.0, flywheelAt(tunable, 15.0), 1e-9);

    publish("Resized", kDefaultTable);
    assertEquals(1500.0, flywheelAt(tunable, 15.0), 1e-9,
        "removing a range must put the curve back on the straight line");
  }

  @Test
  void resetToDefaultDiscardsAnEdit() {
    var tunable = tunable("Reset");

    publish("Reset", kEditedTable);
    assertFalse(tunable.isDefault());

    tunable.resetToDefault();

    assertTrue(tunable.isDefault());
    assertEquals(kDefaultTable, tunable.table());
    assertEquals(1500.0, flywheelAt(tunable, 15.0), 1e-9);
  }

  @Test
  void aPersistentTableIsInEffectStraightAfterAReboot() {
    // All four columns have to come back together: one that did not would return as the committed
    // default beside three tuned ones, which is the worst outcome.
    persistent();
    publish("Persisted", kEditedTable);

    s_server.reboot();
    var tunable = persistent();

    assertEquals(kEditedTable, tunable.table());
    assertEquals(3500.0, flywheelAt(tunable, 15.0), 1e-9);
    for (String column : new String[] {
        "DistancesFeet", "TimeOfFlightSeconds", "HoodAngleDegrees", "FlywheelRpm"}) {
      assertTrue(
          NetworkTableInstance.getDefault()
              .getTopic("/Tunables/TunableShotProfileTest/Persisted/" + column)
              .isPersistent(),
          column + " must be flagged, or nothing survives a reboot");
    }
  }

  @Test
  void aTableNobodyTunedDoesNotHideANewlyCommittedOne() {
    persistent();
    s_server.update();

    s_server.reboot();
    var tunable = persistent(kEditedTable);

    assertEquals(kEditedTable, tunable.table());
    assertTrue(tunable.isDefault());
  }

  @Test
  void aTableTunedInOneColumnIsSavedWhole() {
    // The edited table differs from the default in its flywheel speeds alone.
    persistent();
    publish("Persisted", kEditedTable);

    // Every column of the newly committed table is different, and none of them may be mixed in.
    s_server.reboot();
    var tunable = persistent(
        ShotProfileTable.of(row(12.0, 1.5, 7.0, 1100.0), row(22.0, 2.5, 17.0, 2100.0)));

    assertEquals(kEditedTable, tunable.table());
  }

  private static TunableShotProfile persistent() {
    return persistent(kDefaultTable);
  }

  private static TunableShotProfile persistent(ShotProfileTable committed) {
    return TunableShotProfile.persistent("TunableShotProfileTest/Persisted", kLatency, committed);
  }
}
