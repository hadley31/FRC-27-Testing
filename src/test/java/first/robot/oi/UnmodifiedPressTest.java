package first.robot.oi;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import first.robot.oi.CompetitionDriverControls.UnmodifiedPress;

/** The A button is a close shot on its own, and defending along with the left bumper. */
class UnmodifiedPressTest {
  private boolean m_button = false;
  private boolean m_modifier = false;
  private final UnmodifiedPress m_press = new UnmodifiedPress(() -> m_button, () -> m_modifier);

  private boolean with(boolean button, boolean modifier) {
    m_button = button;
    m_modifier = modifier;
    return m_press.getAsBoolean();
  }

  @Test
  void aButtonOnItsOwnCountsForAsLongAsItIsHeld() {
    assertFalse(with(false, false));
    assertTrue(with(true, false));
    assertTrue(with(true, false));
    assertFalse(with(false, false));
  }

  @Test
  void lettingGoOfTheModifierFirstDoesNotMakeItAPress() {
    assertFalse(with(false, true));
    assertFalse(with(true, true));
    assertFalse(with(true, false));

    assertFalse(with(false, false));
    assertTrue(with(true, false), "but the next one is");
  }

  @Test
  void theModifierEndsAPressItComesInOn() {
    assertTrue(with(true, false));
    assertFalse(with(true, true));
    assertFalse(with(true, false));
  }
}
