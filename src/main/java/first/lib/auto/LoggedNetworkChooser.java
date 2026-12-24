// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.lib.auto;

import java.util.LinkedHashMap;
import java.util.Map;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StringSubscriber;

import first.lib.tuning.LoggedNetworkInput;

/**
 * A drop-down on the dashboard whose pick is logged as an input.
 *
 * <p>Adapted from the class of the same name in AdvantageKit's 2027 alphas, cut down to what
 * {@link ChooserSlot} uses. The 2027 beta removed it in favour of {@code org.wpilib.tunable.Selectable},
 * which differs in two ways that matter here: it publishes under {@code /Tunables} rather than at the
 * path the driver dashboard reads, and it goes back to an earlier pick when that option reappears,
 * where this falls back to the default for good.
 *
 * @param <V> what the options stand for
 */
final class LoggedNetworkChooser<V> extends LoggedNetworkInput {
  private final String m_logKey;
  private final Map<String, V> m_options = new LinkedHashMap<>();
  private String m_defaultChoice = "";
  private String m_selected = "";

  private final StringPublisher m_typePublisher;
  private final StringPublisher m_defaultPublisher;
  private final StringArrayPublisher m_optionsPublisher;
  private final StringPublisher m_activePublisher;
  private final StringSubscriber m_selectedSubscriber;

  private final LoggableInputs m_inputs = new LoggableInputs() {
    @Override
    public void toLog(LogTable table) {
      table.put(m_logKey, m_selected);
    }

    @Override
    public void fromLog(LogTable table) {
      m_selected = table.get(m_logKey, m_defaultChoice);
    }
  };

  /**
   * Publishes an empty chooser.
   *
   * @param key the NetworkTables path to publish at, with or without its leading slash
   */
  LoggedNetworkChooser(String key) {
    m_logKey = removeSlash(key);

    var inst = NetworkTableInstance.getDefault();
    String path = "/" + m_logKey;

    m_typePublisher =
        inst.getStringTopic(path + "/.type").publishEx("string", "{\"mutable\":true}");
    m_typePublisher.set("Selectable");

    m_defaultPublisher =
        inst.getStringTopic(path + "/default").publishEx("string", "{\"mutable\":false}");
    m_defaultPublisher.set(m_defaultChoice);

    m_optionsPublisher =
        inst.getStringArrayTopic(path + "/options").publishEx("string[]", "{\"mutable\":false}");
    m_optionsPublisher.set(new String[0]);

    m_activePublisher =
        inst.getStringTopic(path + "/selected/value").publishEx("string", "{\"mutable\":true}");
    m_activePublisher.set("");

    m_selectedSubscriber = inst.getStringTopic(path + "/selected/tune")
        .subscribe("", PubSubOption.excludePublisher(m_activePublisher));

    periodic();
    register(this);
  }

  /** Adds an option to the end of the list. */
  void add(String name, V value) {
    m_options.put(name, value);
    publishOptions();
  }

  /** Names the option to fall back to when nothing valid is picked. */
  void setDefault(String name) {
    m_defaultChoice = name;
    m_defaultPublisher.set(name);
  }

  /** Removes every option, and the default with them. */
  void clear() {
    m_options.clear();
    publishOptions();
    setDefault("");
  }

  /** The picked value, the default's if there is no valid pick, or null if there is no default. */
  V getSelected() {
    return m_options.containsKey(m_selected)
        ? m_options.get(m_selected)
        : m_options.get(m_defaultChoice);
  }

  @Override
  public void periodic() {
    if (!Logger.hasReplaySource()) {
      for (var update : m_selectedSubscriber.readQueue()) {
        m_selected = update.value;
      }

      if (!m_options.containsKey(m_selected)) {
        m_selected = m_defaultChoice;
      }

      m_activePublisher.set(m_selected);
    }

    Logger.processInputs(prefix, m_inputs);
  }

  private void publishOptions() {
    m_optionsPublisher.set(m_options.keySet().toArray(String[]::new));
  }
}
