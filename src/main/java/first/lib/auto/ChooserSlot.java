package first.lib.auto;

import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.SequencedMap;

import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * One drop-down on the dashboard, as whoever is driving sees it: a list of things to pick from and
 * whichever one is picked.
 *
 * <p>Options are given as a name for each value, and a pick comes back as the value itself. The
 * names exist because a dashboard can only show and send strings; nothing above this interface has
 * to hold one to refer to an option.
 *
 * <p>The options are replaced whenever what may legally go in the slot changes, so an implementation
 * has to cope with its list being rewritten and with the picked value disappearing out from under
 * it. Falling back to the default when that happens is what keeps the slots downstream of a changed
 * one from holding a segment that can no longer follow it.
 *
 * @param <V> what the options stand for
 */
public interface ChooserSlot<V> {
  /**
   * Replaces what this slot offers.
   *
   * <p>Only called when the options have actually changed, so an implementation is free to
   * republish everything.
   *
   * @param options      the values this slot may hold, by the name to show for each, in the order to
   *                     show them
   * @param defaultValue which of them to fall back to when nothing valid is picked, or null to fall
   *                     back to nothing
   */
  void setOptions(SequencedMap<String, V> options, V defaultValue);

  /**
   * What is picked right now.
   *
   * @return the picked value, or null when the slot holds nothing.
   */
  V getSelected();

  /**
   * A slot backed by WPILib's {@link Selectable}, which is what puts it on the dashboard. The pick
   * is logged like any other tunable, so a replay reproduces what really ran.
   *
   * <p>One per key per robot program, so a pick outlives whatever asked for the slot. That is what
   * an opmode-owned chooser needs: the framework rebuilds it every time the opmode is selected.
   *
   * <p>The dashboard's pick is remembered even while it is not on offer. {@link #getSelected()}
   * falls back to the default for as long as that lasts, and goes back to the pick if the option
   * returns. The {@code selected/value} topic holds the pick itself, so a dashboard has to apply the
   * same rule to show what will run.
   *
   * @param <V> what the options stand for
   * @param key the name to publish the chooser under
   * @return the slot for that key, created on the first call
   */
  @SuppressWarnings("unchecked")
  static <V> ChooserSlot<V> networkBacked(String key) {
    return (ChooserSlot<V>) NetworkBacked.s_byKey.computeIfAbsent(key, NetworkBacked::new);
  }

  /** The {@link #networkBacked(String)} implementation, and the registry of them. */
  final class NetworkBacked<V> implements ChooserSlot<V> {
    private static final Map<String, ChooserSlot<?>> s_byKey = new HashMap<>();

    private final Selectable<V> m_chooser = new Selectable<>();

    private NetworkBacked(String key) {
      Tunables.publish(key, m_chooser);
    }

    @Override
    public void setOptions(SequencedMap<String, V> options, V defaultValue) {
      m_chooser.clear();
      options.forEach(m_chooser::add);

      // The chooser names its default rather than holding it, so the name has to be found again.
      options.entrySet().stream()
          .filter(option -> option.getValue() == defaultValue)
          .findFirst()
          .ifPresent(option -> m_chooser.setDefault(option.getKey()));
    }

    @Override
    public V getSelected() {
      return m_chooser.getSelected();
    }
  }

  /**
   * Builds the option map {@link #setOptions} takes, which is a plain insertion-ordered map.
   *
   * @param <V> what the options stand for
   * @return an empty map to fill in dashboard order
   */
  static <V> SequencedMap<String, V> options() {
    return new LinkedHashMap<>();
  }
}
