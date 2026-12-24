package first.lib.tuning;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Rotations;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import first.lib.mechanism.Gains;

/**
 * Covers what has to hold for live tuning to be trustworthy: a setpoint means the same value on the
 * way out as on the way in, each gain is read from its own topic, a mechanism's names are claimed
 * exactly once, and gains tuned in a session are still there after a reboot.
 */
class TuningStateTest {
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
  void aSetpointGivenInAnotherUnitIsTheSameSetpoint() {
    var state = new TuningState<>("Thing", Degrees.of(0), Gains.kZero);

    state.setSetpoint(Rotations.of(0.5));

    assertEquals(180.0, state.setpoint().in(Degrees), 1e-9);
  }

  @Test
  void everyGainIsReadFromItsOwnTopic() {
    var state = new TuningState<>("Gains", Degrees.of(0), Gains.kZero);

    String[] names = {"kS", "kV", "kA", "kG", "kP", "kI", "kD"};
    for (int i = 0; i < names.length; i++) {
      s_server.edit("/Tunables/Tuning/Gains/" + names[i], i + 1);
    }

    assertEquals(new Gains(1, 2, 3, 4, 5, 6, 7), state.gains());
  }

  @Test
  void everyGainStartsAtItsOwnCodeValue() {
    var codeGains = new Gains(1, 2, 3, 4, 5, 6, 7);

    assertEquals(codeGains, new TuningState<>("Gains", Degrees.of(0), codeGains).gains());
  }

  @Test
  void aSecondStateForTheSameNameIsRejected() {
    new TuningState<>("Thing", Degrees.of(0), Gains.kZero);

    // Two instances of a mechanism would share one kP, with only the first hearing an edit to it --
    // a bug you find on the field.
    assertThrows(
        IllegalArgumentException.class,
        () -> new TuningState<>("Thing", Degrees.of(0), Gains.kZero));
  }

  @Test
  void aTuningSessionSurvivesAReboot() {
    new TuningState<>("Persisted", Degrees.of(0), Gains.kZero);
    s_server.edit("/Tunables/Tuning/Persisted/kP", 4.25);
    s_server.edit("/Tunables/Tuning/Persisted/Setpoint", Degrees.of(30).in(Radians));

    s_server.reboot();
    var state = new TuningState<>("Persisted", Degrees.of(0), Gains.kZero);

    assertEquals(4.25, state.gains().kP());
    assertEquals(30.0, state.setpoint().in(Degrees), 1e-9);
  }
}
