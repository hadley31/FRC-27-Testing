package first.lib.command3;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.hardware.hal.HAL;

/**
 * Pins that one press of a button moves a state machine on by one state, which is what lets the
 * driver spin the flywheel up with one press and shoot with the next.
 */
class ButtonTransitionsTest {
  private final Scheduler m_scheduler = Scheduler.createIndependentScheduler();
  private final Command m_stow = Command.noRequirements(Coroutine::park).named("Stow");
  private final Command m_rev = Command.noRequirements(Coroutine::park).named("Rev");
  private final Command m_shoot = Command.noRequirements(Coroutine::park).named("Shoot");

  private boolean m_stowButton = false;
  private boolean m_scoreButton = false;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize(), "HAL failed to initialize");
  }

  /** The part of the teleop state machine that has two transitions in a row on one button. */
  @BeforeEach
  void startMachine() {
    var machine = new StateMachine("Test");
    var stow = machine.addState(m_stow);
    var rev = machine.addState(m_rev);
    var shoot = machine.addState(m_shoot);

    machine.switchFromAny().to(stow).when(() -> m_stowButton);
    ButtonTransitions.switchOnPress(stow, rev, () -> m_scoreButton);
    ButtonTransitions.switchOnPress(rev, shoot, () -> m_scoreButton);
    machine.setInitialState(stow);

    m_scheduler.schedule(machine);
    run();
    assertActive(m_stow);
  }

  private void run() {
    // More than one loop, because a button is held for several.
    for (int loop = 0; loop < 3; loop++) {
      m_scheduler.run();
    }
  }

  private void pressScore() {
    m_scoreButton = true;
    run();
  }

  private void releaseScore() {
    m_scoreButton = false;
    run();
  }

  private void tapStow() {
    m_stowButton = true;
    run();
    m_stowButton = false;
    run();
  }

  private void assertActive(Command expected) {
    var active = List.of(m_stow, m_rev, m_shoot).stream().filter(m_scheduler::isRunning).toList();
    assertEquals(List.of(expected), active);
  }

  @Test
  void onePressMovesOneState() {
    pressScore();
    assertActive(m_rev);
    releaseScore();
    assertActive(m_rev);

    pressScore();
    assertActive(m_shoot);
  }

  @Test
  void aSecondRoundBehavesLikeTheFirst() {
    for (int round = 0; round < 2; round++) {
      pressScore();
      assertActive(m_rev);
      releaseScore();
      pressScore();
      assertActive(m_shoot);
      releaseScore();
      tapStow();
      assertActive(m_stow);
    }
  }

  @Test
  void onePressMovesOneStateAfterBackingOut() {
    pressScore();
    releaseScore();
    // Stowed without shooting, so the second press never came.
    tapStow();
    assertActive(m_stow);

    pressScore();
    assertActive(m_rev);
  }

  @Test
  void aButtonAlreadyDownWhenAStateIsEnteredDoesNotLeaveIt() {
    pressScore();

    // Stow is pressed with score still held. The driver asked for stow, so stow is where to stay.
    tapStow();
    assertActive(m_stow);

    releaseScore();
    pressScore();
    assertActive(m_rev);
  }
}
