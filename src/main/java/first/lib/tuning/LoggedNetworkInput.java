// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.lib.tuning;

import java.util.ArrayList;
import java.util.List;

/**
 * A NetworkTables value that is read once per loop and logged as an input, so a replay sees what the
 * robot saw.
 *
 * <p>Adapted from the class of the same name in AdvantageKit's 2027 alphas. The 2027 beta removed it,
 * along with {@code Logger.registerDashboardInput}, in favour of logging WPILib's own
 * {@code org.wpilib.tunable} values. Those cannot be persisted across a reboot and are published
 * under {@code /Tunables}, so the inputs that need persistence, or that a dashboard already reads
 * from a fixed path, are kept on this instead.
 *
 * <p>AdvantageKit used to refresh these itself before any user code. Now {@code Robot} does, by
 * calling {@link #refreshAll()} first thing in {@code robotPeriodic()}. That is ahead of the
 * scheduler, so every periodic callback, trigger and command sees this loop's values. Opmode
 * callbacks run earlier in the loop than {@code robotPeriodic()}, so anything read from one of those
 * is the previous loop's value.
 */
public abstract class LoggedNetworkInput {
  /** The subtable these are logged under. Dashboards read it by this name, so it stays put. */
  protected static final String prefix = "NetworkInputs";

  private static final List<LoggedNetworkInput> s_inputs = new ArrayList<>();

  /** Creates a new input. It is not refreshed until it is {@linkplain #register registered}. */
  protected LoggedNetworkInput() {
  }

  /**
   * Refreshes every registered input, in the order they were registered.
   *
   * <p>Call exactly once per loop, before the scheduler runs. A second call in the same loop would
   * make {@link LoggedTunable#changedThisLoop()} miss the change.
   */
  public static void refreshAll() {
    // Indexed because refreshing one input is allowed to register another.
    for (int i = 0; i < s_inputs.size(); i++) {
      s_inputs.get(i).periodic();
    }
  }

  /**
   * Has {@link #refreshAll()} drive an input for the rest of the program. There is no way to undo it.
   *
   * @param input the input to refresh every loop
   */
  protected static void register(LoggedNetworkInput input) {
    s_inputs.add(input);
  }

  /** Reads the current value, or takes it from the log during replay. */
  public abstract void periodic();

  /**
   * Turns an NT path into a log key, which has no leading slash.
   *
   * @param key the path, with or without a leading slash
   * @return the path without one
   */
  protected static String removeSlash(String key) {
    return key.startsWith("/") ? key.substring(1) : key;
  }
}
