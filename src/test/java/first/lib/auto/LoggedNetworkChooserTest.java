package first.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;

import org.junit.jupiter.api.Test;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;

import first.lib.tuning.LoggedNetworkInput;

/**
 * Pins what the driver dashboard relies on from {@link LoggedNetworkChooser}: which topic a pick is
 * written to, when it takes effect, and what happens to it when its option goes away.
 */
class LoggedNetworkChooserTest {
  private static StringPublisher pickPublisher(String key) {
    return NetworkTableInstance.getDefault()
        .getStringTopic("/" + key + "/selected/tune").publish();
  }

  private static String published(String key, String leaf) {
    return NetworkTableInstance.getDefault()
        .getStringTopic("/" + key + "/" + leaf).subscribe("missing").get();
  }

  @Test
  void aPickFromTheDashboardTakesEffectOnTheNextRefresh() {
    String key = "LoggedNetworkChooserTest/Pick";
    var chooser = new LoggedNetworkChooser<Integer>(key);
    chooser.add("One", 1);
    chooser.add("Two", 2);
    chooser.setDefault("One");

    LoggedNetworkInput.refreshAll();
    assertEquals(1, chooser.getSelected(), "nothing picked yet, so the default");

    try (var pick = pickPublisher(key)) {
      pick.set("Two");
      assertEquals(1, chooser.getSelected(), "a pick must not land part way through a loop");

      LoggedNetworkInput.refreshAll();
      assertEquals(2, chooser.getSelected());
      assertEquals("Two", published(key, "selected/value"), "the dashboard shows what was accepted");
    }
  }

  @Test
  void aPickWhoseOptionDisappearsIsForgotten() {
    // What makes the auto slots after a changed one clear themselves. WPILib's Selectable differs:
    // it would go back to "Two" as soon as that was on offer again.
    String key = "LoggedNetworkChooserTest/Forgotten";
    var chooser = new LoggedNetworkChooser<Integer>(key);
    chooser.add("One", 1);
    chooser.add("Two", 2);
    chooser.setDefault("One");

    try (var pick = pickPublisher(key)) {
      pick.set("Two");
      LoggedNetworkInput.refreshAll();
      assertEquals(2, chooser.getSelected());

      chooser.clear();
      chooser.add("One", 1);
      chooser.setDefault("One");
      LoggedNetworkInput.refreshAll();
      assertEquals(1, chooser.getSelected());

      chooser.add("Two", 2);
      LoggedNetworkInput.refreshAll();
      assertEquals(1, chooser.getSelected());
    }
  }

  @Test
  void aPickThatWasNeverOfferedIsIgnored() {
    String key = "LoggedNetworkChooserTest/Unknown";
    var chooser = new LoggedNetworkChooser<Integer>(key);
    chooser.add("One", 1);

    try (var pick = pickPublisher(key)) {
      pick.set("Three");
      LoggedNetworkInput.refreshAll();
      assertNull(chooser.getSelected(), "no default was set, so there is nothing to fall back to");
    }
  }
}
