package first.lib.auto;

import java.util.Arrays;
import java.util.Optional;

/**
 * Which side of the field an auto is on, as the drivers see it. Paths are drawn on the left, and mirrored
 * to drive them on the right. See {@link AutoPath#kNoMirrorMarker} for the ones that cannot be.
 */
public enum AutoSide {
  LEFT("Left"),
  RIGHT("Right");

  private final String m_label;

  AutoSide(String label) {
    m_label = label;
  }

  public String label() {
    return m_label;
  }

  AutoSide other() {
    return this == LEFT ? RIGHT : LEFT;
  }

  /** The side something is on, for the blue alliance. */
  static AutoSide at(double y) {
    return y < 0.0 ? LEFT : RIGHT;
  }

  static Optional<AutoSide> fromLabel(String label) {
    return Arrays.stream(values()).filter(side -> side.m_label.equals(label)).findFirst();
  }
}
