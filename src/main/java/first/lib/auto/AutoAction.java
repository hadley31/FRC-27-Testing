package first.lib.auto;

import static org.wpilib.units.Units.Seconds;

import java.util.Optional;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.units.measure.Time;

/**
 * Something the robot can do in an auto besides drive: what an event marker of the same name in
 * Choreo asks for.
 *
 * @param name      what a marker has to be called to ask for this
 * @param command   builds the command. Called once for each time the action is asked for
 * @param timeLimit how long the rest of the auto waits for this, unless the auto says otherwise. Empty
 *                  if the auto does not wait for it at all
 */
public record AutoAction(String name, Supplier<Command> command, Optional<Time> timeLimit) {
  /** Does nothing for a while. For letting an alliance partner go first. */
  public static final AutoAction kWait = awaited(
      "Wait", Seconds.of(1), () -> Command.noRequirements(Coroutine::park).named("Wait"));

  /**
   * An action that is started and left to run, while the robot goes on driving. It runs until it
   * finishes, until something else needs the same mechanism, or until the opmode ends.
   */
  public static AutoAction started(String name, Supplier<Command> command) {
    return new AutoAction(name, command, Optional.empty());
  }

  /**
   * An action the robot does not drive on from until it is over. It can also be a step of its own.
   *
   * @param timeLimit when to give up on it. A command that never finishes, like a shot on a robot that
   *                  cannot tell when it is empty, takes exactly this long
   */
  public static AutoAction awaited(String name, Time timeLimit, Supplier<Command> command) {
    return new AutoAction(name, command, Optional.of(timeLimit));
  }

  public boolean isAwaited() {
    return timeLimit.isPresent();
  }
}
