package first.lib.mechanism.position;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import first.lib.mechanism.Gains;
import first.lib.mechanism.sim.MechanismModel;
import first.lib.mechanism.sim.TalonFXMechanismSim;
import first.lib.util.PhoenixUtil;

/**
 * A position mechanism driven by a TalonFX, such as an elevator on a drum or a slide on a pinion.
 *
 * <p>The Talon only knows rotations, so its configuration is in rotations of the output -- the drum or
 * the pinion -- travel limits and gains included. Everything crossing this interface is a distance,
 * and this is the only place that converts between the two.
 *
 * <p>The zero lives in the Talon, which loses count of its turns when it loses power, and its zero with
 * them. The mechanism has to be zeroed again each time the robot is switched on, before it is moved:
 * until then its travel limits are as wrong as its position.
 * {@link TalonFXFusedCANcoderPositionMechanismIO} is the one that remembers.
 */
public class TalonFXPositionMechanismIO implements PositionMechanismIO {
  private final TalonFX m_motor;
  private final StatusSignal<Angle> m_position;
  private final StatusSignal<AngularVelocity> m_angularVelocity;

  private final DoubleFunction<ControlRequest> m_positionControl;
  private final VoltageOut m_voltage = new VoltageOut(0);
  private final TorqueCurrentFOC m_current = new TorqueCurrentFOC(0);

  /** Everything the motor was told about the mechanism. */
  private final TalonFXConfiguration m_config;

  /** Held so the followers live as long as this does. Nothing else reads them. */
  private final List<TalonFX> m_followers = new ArrayList<>();

  /** What the motor moves in simulation. Empty on the robot, where it moves the real thing. */
  private Optional<TalonFXMechanismSim> m_sim = Optional.empty();

  private final double m_metersPerRotation;

  /**
   * @param travelPerRotation how far the mechanism moves for one rotation of the output, which for a
   *     drum or a pinion is its circumference. Multiplied by the number of stages for a cascading
   *     elevator measured at its carriage. Always positive: a mechanism that runs backwards wants the
   *     motor inverted in {@code config}
   * @param config how the mechanism is geared and limited, in rotations of the output. Required
   *     rather than optional, because a motor left on factory settings measures rotor turns and has
   *     no idea where to stop
   */
  public TalonFXPositionMechanismIO(
      int port, CANBus bus, Distance travelPerRotation, TalonFXConfiguration config) {
    PhoenixUtil.requireTravelLimits(port, config);
    m_motor = new TalonFX(port, bus);
    m_metersPerRotation = travelPerRotation.in(Meters);
    m_config = config;
    PhoenixUtil.tryUntilOk(() -> m_motor.getConfigurator().apply(m_config));

    m_position = m_motor.getPosition();
    m_angularVelocity = m_motor.getVelocity();
    m_positionControl = PhoenixUtil.positionControl(m_config);
  }

  /**
   * Adds a second motor driving the same mechanism, which does whatever this one does from here on.
   * {@link PhoenixUtil#createFollower} says how it is configured.
   *
   * @param port the second motor's CAN id, on the same bus as the first
   * @param alignment whether it is mounted the same way round as the first or facing it
   * @return this, so the motor can be added where the IO is built
   */
  public TalonFXPositionMechanismIO withFollower(int port, MotorAlignmentValue alignment) {
    m_followers.add(PhoenixUtil.createFollower(m_motor, port, alignment, m_config));
    return this;
  }

  /**
   * Gives the motor something to move in simulation, where there is nothing attached to it.
   *
   * @return this, so the model can be added where the IO is built
   */
  public TalonFXPositionMechanismIO withSimModel(MechanismModel model) {
    m_sim = Optional.of(new TalonFXMechanismSim(m_motor, Optional.empty(), m_config, model));
    return this;
  }

  @Override
  public void updateInputs(PositionMechanismInputsAutoLogged inputs) {
    m_sim.ifPresent(TalonFXMechanismSim::update);
    BaseStatusSignal.refreshAll(m_position, m_angularVelocity);
    inputs.currentPosition = Meters.of(m_position.getValue().in(Rotations) * m_metersPerRotation);
    inputs.currentVelocity = MetersPerSecond.of(
        m_angularVelocity.getValue().in(RotationsPerSecond) * m_metersPerRotation);
  }

  @Override
  public void setTargetPosition(Distance position) {
    m_motor.setControl(m_positionControl.apply(position.in(Meters) / m_metersPerRotation));
  }

  /**
   * {@inheritDoc}
   *
   * <p>By telling the Talon where it is, so that the travel limits it enforces for itself agree. It is a
   * blocking CAN write, which is fine for somebody pressing the zero button.
   *
   * @return always zero, since the Talon's own zero is now in the right place
   */
  @Override
  public Distance zero(Distance home) {
    PhoenixUtil.tryUntilOk(() -> m_motor.setPosition(home.in(Meters) / m_metersPerRotation));
    return Meters.zero();
  }

  /**
   * Does nothing, because there is no stored offset that would be right. While the Talon has power it
   * still has its zero, and taking an offset off as well would apply it twice. Once it has lost power,
   * its count of turns is gone and no number brings it back.
   */
  @Override
  public void setZeroOffset(Distance offset) {
  }

  /** Always zero, since the Talon is where the zero lives. */
  @Override
  public Distance getConfiguredZeroOffset() {
    return Meters.zero();
  }

  @Override
  public void setVoltage(Voltage voltage) {
    m_motor.setControl(m_voltage.withOutput(voltage));
  }

  @Override
  public void setCurrent(Current current) {
    m_motor.setControl(m_current.withOutput(current));
  }

  @Override
  public void halt() {
    m_motor.stopMotor();
  }

  @Override
  public Gains getConfiguredGains() {
    return PhoenixUtil.gainsOf(m_config.Slot0);
  }

  @Override
  public void setGains(Gains gains) {
    // Onto the slot it was configured with, which also says how gravity acts on the mechanism.
    var slot0Configs = m_config.Slot0.clone()
        .withKS(gains.kS())
        .withKV(gains.kV())
        .withKA(gains.kA())
        .withKG(gains.kG())
        .withKP(gains.kP())
        .withKI(gains.kI())
        .withKD(gains.kD());
    PhoenixUtil.tryUntilOk(() -> m_motor.getConfigurator().apply(slot0Configs));
  }
}
