package first.lib.command3;

import java.util.function.BooleanSupplier;

import org.wpilib.command3.StateMachine;

/** Moves a {@link StateMachine} from one state to the next on button presses. */
public final class ButtonTransitions {
  private ButtonTransitions() {
  }

  /**
   * Switches from {@code from} to {@code to} when {@code button} is pressed while {@code from} is
   * active. A button that is already down when the state is entered has to be let go first.
   *
   * <p>{@code from.switchTo(to).when(button)} does not ask for that. A state machine checks a new
   * state's transitions in the same loop that enters it, so with two transitions in a row on one
   * button, a single press can take both and skip the state between them.
   */
  public static void switchOnPress(
      StateMachine.State from, StateMachine.State to, BooleanSupplier button) {
    var press = new NewPress(button);
    from.onEnter(press::reset);
    from.switchTo(to).when(press);
  }

  /** True while the button is down, once it has been seen up since the last reset. */
  private static final class NewPress implements BooleanSupplier {
    private final BooleanSupplier m_button;
    private boolean m_seenUp = false;

    private NewPress(BooleanSupplier button) {
      m_button = button;
    }

    private void reset() {
      m_seenUp = false;
    }

    @Override
    public boolean getAsBoolean() {
      boolean down = m_button.getAsBoolean();
      m_seenUp |= !down;
      return down && m_seenUp;
    }
  }
}
