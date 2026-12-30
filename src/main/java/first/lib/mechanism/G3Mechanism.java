package first.lib.mechanism;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Volts;

import java.util.Optional;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.NeedsNameBuilderStage;
import org.wpilib.command3.Trigger;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.Measure;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

import first.lib.tuning.TuningState;
import first.lib.util.UnitDoubleConverter;

/**
 * A mechanism driven to a single measured quantity -- an angle, a position, a speed -- through one
 * IO layer.
 *
 * <p>A class rather than an interface, which is what lets it hold the three things every mechanism
 * has: its IO, its inputs, and its tuning state. Those used to be a field and a {@code getIO()}
 * override repeated in every mechanism, plus an identity-keyed cache standing in for the field a
 * tuning state could not have. A subclass now declares what it is and nothing else; see
 * {@code Turret}.
 *
 * <p>The constructor wires the mechanism up as well as building it -- the inputs are refreshed every
 * loop and the tuning command is published -- so the registration cannot be left out of a new
 * mechanism by forgetting a line. That does hand {@code this} to the scheduler and to
 * {@link Tunables} before the subclass's own constructor has run, which is safe here because
 * nothing dereferences it until the scheduler first runs: a periodic callback and a published
 * tunable are both read later. A subclass whose {@link #getName()} depended on its own fields would
 * break that, which is reason enough not to write one.
 *
 * @param <T> the IO interface this mechanism talks to
 * @param <I> the inputs class {@code T} populates
 * @param <U> the measure this mechanism is commanded in
 */
public abstract class G3Mechanism<T extends G3MechanismIO<I>, I extends LoggableInputs, U extends Measure<?>>
    implements Mechanism, LoggedComponent<T, I> {
  // What the motor can be asked to do, as it appears in the log, and where the number asked for goes.
  private static final String kTarget = "Target";
  private static final String kVoltage = "Voltage";
  private static final String kCurrent = "Current";
  private static final String kHalt = "Halt";

  private final T m_io;
  private final I m_inputs;
  private final UnitDoubleConverter<U> m_measureType;
  private final TuningState<U> m_tuningState;
  private Optional<U> m_target = Optional.empty();

  /**
   * @param io the IO layer to command and read
   * @param inputs the inputs object {@code io} fills, supplied by the subclass for its dimension
   * @param measureType the unit this mechanism is described in -- passed rather than left to an
   *     overridable method, because the tuning state built below needs it before a subclass
   *     constructor could have set anything
   */
  protected G3Mechanism(T io, I inputs, UnitDoubleConverter<U> measureType) {
    m_io = io;
    m_inputs = inputs;
    m_measureType = measureType;

    Gains configuredGains = io.getConfiguredGains();
    m_tuningState = new TuningState<>(getName(), measureType.of(0.0), configuredGains);

    // Gains saved in a tuning session have to reach the motor at boot. Only the tuning command would
    // take them there otherwise, and nobody runs that in a match.
    Gains gains = m_tuningState.gains();
    if (!gains.equals(configuredGains)) {
      io.setGains(gains);
    }

    getRegisteredScheduler().addPeriodic(this::update);

    publishCommand("Tune", tuningCommand());
  }

  /**
   * Puts a command on the dashboard as a button, at {@code Commands/<mechanism name>/<name>}, so that
   * everything a mechanism can be told to do from there sits in one folder.
   *
   * @param name what the button does, without the mechanism's name, such as {@code Tune}
   * @param command the command to schedule when the button is pressed, and cancel when it is released
   */
  protected final void publishCommand(String name, Command command) {
    Tunables.publish("Commands/%s/%s".formatted(getName(), name), command);
  }

  @Override
  public final T getIO() {
    return m_io;
  }

  @Override
  public final I getInputs() {
    return m_inputs;
  }

  /**
   * Resolves the two inherited defaults, which Java will not pick between: {@link Mechanism} and
   * {@link LoggedComponent} each supply a {@code getName()}. They agree -- both are the class's
   * simple name -- but a mechanism's name is the one the scheduler and every command name is built
   * from, so that is the one deferred to here.
   */
  @Override
  public String getName() {
    return Mechanism.super.getName();
  }

  /**
   * A mechanism that is its own component: there is no outer mechanism to be filed beneath.
   *
   * @return {@code this}
   */
  @Override
  public final G3Mechanism<T, I, U> getMechanism() {
    return this;
  }

  /**
   * Just the mechanism's name, rather than {@code getMechanism()/getName()} as it would be for a
   * component with an owner -- which here is the same name twice.
   */
  @Override
  public String getLogPrefix() {
    return getName();
  }

  public abstract U getCurrentMeasurement();

  /**
   * Where this mechanism is being sent, or empty if it is not being sent anywhere: it has not been told
   * to do anything yet, it has been halted, or its motor was given an output of its own to run at.
   *
   * <p>Remembered here rather than read back from the IO as an input. Inputs are replaced from the log
   * during replay, so a changed command would be judged against the target the old code chose.
   */
  public final Optional<U> getTarget() {
    return m_target;
  }

  /** Sends the mechanism to {@code target}. */
  public void setTarget(U target) {
    recordRequest(kTarget, Optional.of(target));
    // In the base unit, like the inputs it is compared with. The logger would otherwise keep whatever
    // unit each caller happened to use, and the numbers would change meaning from one to the next.
    Logger.recordOutput(
        getLogPrefix() + "/" + kTarget, target.baseUnitMagnitude(), target.baseUnit());

    commandTarget(target);
  }

  /** Hands a target to the IO. Called by {@link #setTarget}, which is what everything else uses. */
  protected abstract void commandTarget(U target);

  /**
   * Runs the motor on a fixed voltage, instead of sending the mechanism anywhere. For moving it by hand or
   * up against a stop, where the voltage also limits how fast it goes.
   */
  public void setVoltage(Voltage voltage) {
    recordRequest(kVoltage, Optional.empty());
    Logger.recordOutput(getLogPrefix() + "/" + kVoltage, voltage.in(Volts), Volts);
    getIO().setVoltage(voltage);
  }

  /**
   * Runs the motor on a fixed current, instead of sending the mechanism anywhere. For finding out what it
   * takes to move it, in the unit its gains are in. Nothing here limits how fast it goes.
   */
  public void setCurrent(Current current) {
    recordRequest(kCurrent, Optional.empty());
    Logger.recordOutput(getLogPrefix() + "/" + kCurrent, current.in(Amps), Amps);
    getIO().setCurrent(current);
  }

  /** Stops the motor. The mechanism is then not being sent anywhere, so it is not on target either. */
  public void halt() {
    recordRequest(kHalt, Optional.empty());
    getIO().halt();
  }

  /**
   * @param kind what the motor is doing now, for the log. The numbers logged for the other kinds stay as
   *     they last were, so nothing else would say which of them is in force
   */
  private void recordRequest(String kind, Optional<U> target) {
    m_target = target;
    Logger.recordOutput(getLogPrefix() + "/Request", kind);
  }

  public abstract boolean isNear(U measure, U tolerance);

  public boolean isNear(U measure) {
    return isNear(measure, getDefaultTolerance());
  }

  /** Whether this mechanism is where it is being sent. It is not if it is not being sent anywhere. */
  public boolean isNearTarget(U tolerance) {
    return getTarget().filter(target -> isNear(target, tolerance)).isPresent();
  }

  public boolean isNearTarget() {
    return isNearTarget(getDefaultTolerance());
  }

  public Trigger isNearTargetTrigger(U tolerance) {
    return new Trigger(() -> isNearTarget(tolerance));
  }

  public Trigger isNearTargetTrigger() {
    return isNearTargetTrigger(getDefaultTolerance());
  }

  public Trigger isNearTrigger(Supplier<U> targetSupplier, U tolerance) {
    return new Trigger(() -> isNear(targetSupplier.get(), tolerance));
  }

  public Trigger isNearTrigger(U target, U tolerance) {
    return isNearTrigger(() -> target, tolerance);
  }

  public Trigger isNearTrigger(Supplier<U> targetSupplier) {
    return isNearTrigger(targetSupplier, getDefaultTolerance());
  }

  public Trigger isNearTrigger(U target) {
    return isNearTrigger(() -> target, getDefaultTolerance());
  }

  public NeedsNameBuilderStage setTargetCommand(Supplier<U> targetSupplier) {
    return run(coroutine -> {
      while (true) {
        setTarget(targetSupplier.get());
        coroutine.yield();
      }
    });
  }

  public NeedsNameBuilderStage setTargetCommand(U target) {
    return setTargetCommand(() -> target);
  }

  /**
   * Runs the motor on a voltage until the command ends, and then stops it. The stopping is done with
   * {@code whenExited}, so giving the command another of those replaces it.
   */
  public NeedsNameBuilderStage setVoltageCommand(Supplier<Voltage> voltageSupplier) {
    return run(coroutine -> {
      while (true) {
        setVoltage(voltageSupplier.get());
        coroutine.yield();
      }
    }).whenExited(this::halt);
  }

  public NeedsNameBuilderStage setVoltageCommand(Voltage voltage) {
    return setVoltageCommand(() -> voltage);
  }

  /**
   * Runs the motor on a current until the command ends, and then stops it. The stopping is done with
   * {@code whenExited}, so giving the command another of those replaces it.
   */
  public NeedsNameBuilderStage setCurrentCommand(Supplier<Current> currentSupplier) {
    return run(coroutine -> {
      while (true) {
        setCurrent(currentSupplier.get());
        coroutine.yield();
      }
    }).whenExited(this::halt);
  }

  public NeedsNameBuilderStage setCurrentCommand(Current current) {
    return setCurrentCommand(() -> current);
  }

  public Command haltCommand() {
    return run(coroutine -> {
      halt();
      coroutine.park();
    }).named("Halt %s".formatted(getName()));
  }

  public abstract U getDefaultTolerance();

  /**
   * Runs the mechanism at the setpoint and gains on the dashboard, as they are edited.
   *
   * <p>The setpoint starts as wherever the mechanism is, so starting this moves nothing. Any other place
   * to start from could be one the mechanism cannot get to, or is not expected to leave for.
   */
  public Command tuningCommand() {
    TuningState<U> tuning = getTuningState();

    return run(coroutine -> {
      Gains applied = null;
      tuning.setSetpoint(getCurrentMeasurement());

      while (true) {
        // Compared with what was last applied, so there is one write on entry and one per edit.
        // Applying gains to a Talon is a retrying blocking CAN config write, which is far too slow
        // to repeat every loop.
        Gains gains = tuning.gains();
        if (!gains.equals(applied)) {
          getIO().setGains(gains);
          applied = gains;
        }

        setTarget(tuning.setpoint());
        coroutine.yield();
      }
    }).named("Tune %s".formatted(getName()));
  }

  /**
   * The unit this mechanism is described in: whatever a person would say out loud. It is not the unit
   * its inputs are logged in, nor the one its setpoint is published in, both of which are base units.
   *
   * <p>Supplied by the unit-specialized subclasses -- {@code AngleMechanism} and friends -- alongside
   * the default tolerance, since both are properties of the dimension rather than of the mechanism.
   */
  public final UnitDoubleConverter<U> getMeasureType() {
    return m_measureType;
  }

  /** This mechanism's published setpoint and gains. */
  public final TuningState<U> getTuningState() {
    return m_tuningState;
  }
}
