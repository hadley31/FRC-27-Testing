package first.lib.tuning;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Rotations;

import java.util.Arrays;
import java.util.List;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.AlertSim;


/**
 * Pins what {@link TrackedTunables} adds to WPILib's tunables, all of which fails silently if it
 * regresses: that a saved value beats the code default, that the topic is flagged so the server
 * saves it, that a quantity is labelled with its unit, and that each value off its default has an
 * alert.
 */
class TrackedTunablesTest {
  private static final NetworkTableInstance s_inst = NetworkTableInstance.getDefault();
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

  @Test
  void aFreshValueStartsAtTheCodeDefault() {
    assertEquals(1.5, TrackedTunables.addPersistentDouble("Test/Fresh", 1.5).get());
    assertTrue(TrackedTunables.addBoolean("Test/FreshSwitch", true).get());
  }

  @Test
  void aDashboardEditReachesTheTunable() {
    var tunable = TrackedTunables.addPersistentDouble("Test/Edited", 1.0);

    s_server.edit("/Tunables/Test/Edited", 4.0);

    assertEquals(4.0, tunable.get());
  }

  @Test
  void aSavedValueBeatsTheCodeDefaultAfterAReboot() {
    TrackedTunables.addPersistentDouble("Test/Saved", 1.0);
    s_server.edit("/Tunables/Test/Saved", 3.5);

    s_server.reboot();
    var tunable = TrackedTunables.addPersistentDouble("Test/Saved", 1.0);

    assertEquals(3.5, tunable.get(), "available straight away, not after the first loop");
    // Publishing the declaration must not have stamped the default over what was saved, which would
    // only be noticed at the reboot after this one.
    s_server.update();
    assertEquals(3.5, s_inst.getDoubleTopic("/Tunables/Test/Saved").subscribe(0.0).get());
  }

  @Test
  void aSavedArrayBeatsTheCodeDefaultAfterAReboot() {
    double[] committed = {1.0, 2.0};
    TrackedTunables.addDoubleArray("Test/SavedArray", committed, true, () -> {
    }).set(new double[] {5.0, 6.0, 7.0});
    s_server.update();

    s_server.reboot();
    var tunable = TrackedTunables.addDoubleArray("Test/SavedArray", committed, true, () -> {
    });

    assertArrayEquals(new double[] {5.0, 6.0, 7.0}, tunable.get());
  }

  @Test
  void savedTextBeatsTheCodeDefaultAfterAReboot() {
    TrackedTunables.addPersistentString("Test/Text", "code");
    TrackedTunables.addPersistentStringArray("Test/List", new String[] {"code"}, () -> {
    });
    s_server.edit("/Tunables/Test/Text", "picked, with \"quotes\"");
    s_server.edit("/Tunables/Test/List", new String[] {"one", "two (2)"});

    s_server.reboot();
    var text = TrackedTunables.addPersistentString("Test/Text", "code");
    var list = TrackedTunables.addPersistentStringArray("Test/List", new String[] {"code"}, () -> {
    });

    assertEquals("picked, with \"quotes\"", text.get());
    assertArrayEquals(new String[] {"one", "two (2)"}, list.get());
  }

  @Test
  void onlyPersistentValuesAreFlaggedForTheServerToSave() {
    TrackedTunables.addPersistentDouble("Test/Persistent", 2.0).set(3.0);
    TrackedTunables.addPersistentMeasure("Test/PersistentAngle", Degrees.of(1)).set(Degrees.of(2));
    // A persisted kill switch from a debug session would still be set at the next event.
    TrackedTunables.addBoolean("Test/Switch", false).set(true);
    TrackedTunables.addMeasure("Test/Angle", Degrees.of(1)).set(Degrees.of(2));
    s_server.update();

    assertTrue(s_inst.getTopic("/Tunables/Test/Persistent").isPersistent());
    assertTrue(s_inst.getTopic("/Tunables/Test/PersistentAngle").isPersistent());
    assertFalse(s_inst.getTopic("/Tunables/Test/Switch").isPersistent());
    assertFalse(s_inst.getTopic("/Tunables/Test/Angle").isPersistent());
  }

  @Test
  void aValueNobodyTunedDoesNotHideANewCodeDefault() {
    TrackedTunables.addPersistentDouble("Test/Untouched", 0.0);
    s_server.update();

    // A code deploy: same robot, new number in the source.
    s_server.reboot();

    assertEquals(40.0, TrackedTunables.addPersistentDouble("Test/Untouched", 40.0).get());
  }

  @Test
  void aTunedValueStopsBeingSavedOnceItIsInTheCode() {
    TrackedTunables.addPersistentDouble("Test/Committed", 1.0);
    s_server.edit("/Tunables/Test/Committed", 3.5);

    // The tuned number has been copied into the source, which is where it belongs.
    s_server.reboot();
    TrackedTunables.addPersistentDouble("Test/Committed", 3.5);
    s_server.update();

    // So the next change to the source is not up against a copy of the last one.
    s_server.reboot();
    assertEquals(5.0, TrackedTunables.addPersistentDouble("Test/Committed", 5.0).get());
  }

  @Test
  void aMeasureIsPublishedInItsBaseUnitAndLabelledWithIt() {
    // The label is what a dashboard goes by to show 2.5 degrees for a topic holding 0.0436.
    var tunable = TrackedTunables.addMeasure("Test/Aim", Degrees.of(2.5));
    s_server.update();

    var topic = s_inst.getDoubleTopic("/Tunables/Test/Aim");
    assertEquals(Degrees.of(2.5).in(Radians), topic.subscribe(Double.NaN).get(), 1e-12);
    assertEquals("\"rad\"", topic.getProperty("unit"));

    s_server.edit("/Tunables/Test/Aim", Math.PI / 2);
    assertEquals(90.0, tunable.get().in(Degrees), 1e-9);
  }

  @Test
  void aSavedMeasureBeatsTheCodeDefaultAfterAReboot() {
    TrackedTunables.addPersistentMeasure("Test/SavedAngle", Degrees.of(0));
    s_server.edit("/Tunables/Test/SavedAngle", Math.PI);

    s_server.reboot();
    // Declared in another unit this time. The number saved must still mean the same angle.
    var tunable = TrackedTunables.addPersistentMeasure("Test/SavedAngle", Rotations.of(0));

    assertEquals(180.0, tunable.get().in(Degrees), 1e-9);
  }

  @Test
  void aDashboardThatPublishesFirstCannotStopAValueBeingSaved() {
    // A dashboard left open through a reboot reconnects while the robot is still starting, and the
    // server takes a topic's properties only from whoever publishes it first.
    try (var dashboard = s_inst.getDoubleTopic("/Tunables/Test/Raced").publish();
        var other = s_inst.getDoubleArrayTopic("/Tunables/Test/RacedArray").publish()) {
      TrackedTunables.addPersistentMeasure("Test/Raced", Degrees.of(1)).set(Degrees.of(2));
      TrackedTunables.addDoubleArray("Test/RacedArray", new double[] {1.0}, true, () -> {
      });
      s_server.update();

      assertTrue(s_inst.getTopic("/Tunables/Test/Raced").isPersistent());
      assertEquals("\"rad\"", s_inst.getTopic("/Tunables/Test/Raced").getProperty("unit"));
      assertTrue(s_inst.getTopic("/Tunables/Test/RacedArray").isPersistent());
    }
  }

  @Test
  void eachOffDefaultPersistentValueHasItsOwnAlert() {
    var gain = TrackedTunables.addPersistentDouble("Test/Gain", 1.0);
    var angle = TrackedTunables.addPersistentMeasure("Test/Angle", Degrees.of(10));
    TrackedTunables.addPersistentDouble("Test/Untouched", 1.0);
    TrackedTunables.refresh();
    assertEquals(List.of(), activeAlerts());

    gain.set(7.0);
    angle.set(Degrees.of(20));
    TrackedTunables.refresh();
    assertEquals(
        List.of("Test/Angle = 20.00 ° (code: 10.00 °)", "Test/Gain = 7.0 (code: 1.0)"),
        activeAlerts());

    // Putting one back clears that one alone.
    angle.set(Degrees.of(10));
    TrackedTunables.refresh();
    assertEquals(List.of("Test/Gain = 7.0 (code: 1.0)"), activeAlerts());
  }

  @Test
  void anAlertKeepsUpWithTheValueWhileItIsRaised() {
    var tuned = TrackedTunables.addPersistentDouble("Test/Tuned", 1.0);
    tuned.set(7.0);
    TrackedTunables.refresh();

    tuned.set(8.0);
    TrackedTunables.refresh();

    assertEquals(List.of("Test/Tuned = 8.0 (code: 1.0)"), activeAlerts());
  }

  @Test
  void aSwitchThatResetsAtBootDoesNotRaiseAnAlert() {
    // It cannot outlive this session, so a driver who flips one on purpose should not be nagged.
    TrackedTunables.addBoolean("Test/Flipped", false).set(true);
    TrackedTunables.refresh();

    assertEquals(List.of(), activeAlerts());
  }

  @Test
  void aValueEqualToItsDefaultInAnotherUnitIsNotOffDefault() {
    TrackedTunables.addPersistentMeasure("Test/Same", Degrees.of(90)).set(Rotations.of(0.25));
    TrackedTunables.refresh();

    assertEquals(List.of(), activeAlerts());
  }

  @Test
  void aDuplicateNameIsRejected() {
    TrackedTunables.addPersistentDouble("Test/Duplicate", 1.0);

    // The framework would only warn, and leave the second one deaf to the dashboard.
    assertThrows(
        IllegalArgumentException.class,
        () -> TrackedTunables.addPersistentDouble("/Test/Duplicate", 2.0));
  }

  /** The text of every raised tunable alert as the driver station sees it, sorted. */
  private static List<String> activeAlerts() {
    return Arrays.stream(AlertSim.getActive())
        .filter(info -> TrackedTunables.kAlertGroup.equals(info.group))
        .map(info -> info.text)
        .sorted()
        .toList();
  }
}
