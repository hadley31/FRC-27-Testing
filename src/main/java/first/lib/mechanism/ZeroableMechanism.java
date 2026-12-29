package first.lib.mechanism;

import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.command3.Command;
import org.wpilib.tunable.Tunable;
import org.wpilib.units.Measure;

import first.lib.tuning.TrackedTunables;
import first.lib.util.UnitDoubleConverter;

/**
 * A mechanism whose measurement means a place rather than a rate, and which therefore has a zero
 * that can be lost: an angle or a position, not a velocity.
 *
 * <p>The zero is one stored number -- the raw reading the mechanism gives when it is physically at
 * zero -- and {@link ZeroableMechanismIO} applies it, so nothing above here sees a raw sensor
 * value. {@link #zero()} is the whole operation: put the mechanism at its home, call it, and the offset
 * that makes it so is saved and handed to the IO. Home is zero itself unless the mechanism cannot get
 * there; see {@link #getHomeMeasurement()}.
 *
 * <p>The constructor puts that on the dashboard twice over: as a button at
 * {@code Commands/<mechanism name>/Zero}, and as the offset itself at
 * {@code <mechanism name>/ZeroOffset}, which a person can read and type into -- a
 * number off yesterday's log goes back in without a code deploy. A typed offset reaches the IO at
 * the next restart rather than straight away, because the hand-off happens here; the button is the
 * path that takes effect immediately.
 *
 * <p>Only an IO with an absolute sensor has a use for the stored number. One that counts a motor's turns
 * keeps its zero in the motor for as long as that has power, always answers with an offset of zero, and
 * takes no notice of one typed in.
 *
 * @param <T> the IO interface this mechanism talks to
 * @param <I> the inputs class {@code T} populates
 * @param <U> the measure this mechanism's position is expressed in
 */
public abstract class ZeroableMechanism<T extends ZeroableMechanismIO<I, U>, I extends LoggableInputs, U extends Measure<?>>
    extends G3Mechanism<T, I, U> {
  /**
   * The stored zero offset, which is the one from the code until the mechanism is zeroed.
   *
   * <p>Persistent, so a zero found at 4pm is still there after the next code deploy -- that is the
   * whole point. It is also why every zeroed mechanism has one of {@link TrackedTunables}'
   * driver-station alerts, which is that alert doing its job: a robot running a stored offset is by
   * definition running a number its source does not contain.
   */
  private final Tunable<U> m_zeroOffset;

  protected ZeroableMechanism(T io, I inputs, UnitDoubleConverter<U> measureType) {
    super(io, inputs, measureType);

    m_zeroOffset = TrackedTunables.addPersistentMeasure(
        "%s/ZeroOffset".formatted(getName()), io.getConfiguredZeroOffset());

    // The point of storing the offset at all: one found yesterday has to reach the IO at boot, and
    // nothing else would take it there.
    io.setZeroOffset(m_zeroOffset.get());

    publishCommand("Zero", zeroCommand());
  }

  /** This mechanism's stored zero offset, which survives a reboot. */
  public final Tunable<U> getZeroOffset() {
    return m_zeroOffset;
  }

  /**
   * What the mechanism reads at the place it is put to be zeroed.
   *
   * <p>Zero, unless a subclass says otherwise. One that only travels between 10 and 30 degrees can never
   * be put at zero, so it answers with 10 and is zeroed against its lower stop. That leaves zero meaning
   * what it did, which matters to an arm: gravity is worked out from the angle to horizontal, not from
   * the angle to a stop.
   */
  protected U getHomeMeasurement() {
    return getMeasureType().of(0.0);
  }

  /**
   * Takes the mechanism to be at its {@linkplain #getHomeMeasurement() home} right now: the IO applies
   * it, and the offset it worked out is stored so it is still there tomorrow.
   */
  public void zero() {
    m_zeroOffset.set(getIO().zero(getHomeMeasurement()));
  }

  /**
   * The command the dashboard button runs.
   *
   * <p>It claims <b>no</b> mechanisms, deliberately. Zeroing happens with the robot disabled and
   * someone's hands on the mechanism, and the scheduler refuses to schedule a command requiring a
   * mechanism that is not {@code controllableDuringDisabled} -- so a command that took ownership
   * would be a button that does nothing exactly when it is needed. There is nothing to own anyway:
   * the work is a single value write that finishes on the tick it starts.
   */
  public Command zeroCommand() {
    return Command.noRequirements(coroutine -> zero()).named("Zero %s".formatted(getName()));
  }
}
