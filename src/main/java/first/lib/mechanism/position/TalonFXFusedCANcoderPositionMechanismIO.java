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
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import first.lib.mechanism.Gains;
import first.lib.mechanism.angle.TalonFXFusedCANcoderAngleMechanismIO;
import first.lib.mechanism.sim.MechanismModel;
import first.lib.mechanism.sim.TalonFXMechanismSim;
import first.lib.util.PhoenixUtil;

/**
 * A position mechanism driven by a TalonFX reading a fused CANcoder, whose zero lives in the
 * CANcoder's {@code MagnetOffset}. {@link TalonFXFusedCANcoderAngleMechanismIO} explains why there
 * rather than in this program.
 *
 * <h2>How much of the travel survives a power cycle</h2>
 *
 * <p>A CANcoder is absolute over one of its own rotations, and at power-on that is all it knows. Which
 * leaves two ways to use this:
 *
 * <ul>
 *   <li>Geared so that the CANcoder turns less than once over the whole travel, the mechanism can be
 *       switched on anywhere and knows where it is.
 *   <li>Mounted on something that turns more than that, such as an elevator's drum, it has to be
 *       switched on within the one rotation around zero. Resting at the bottom usually sees to that, as
 *       long as the bottom is zero or close to it.
 * </ul>
 *
 * <p>Either way, {@code AbsoluteSensorDiscontinuityPoint} says which rotation that is, by saying where it
 * ends: 0.5, unless configured otherwise, for half a rotation either side of zero. A mechanism that only
 * ever travels up from zero wants it nearer 1. The CANcoder only looks at it when it powers up, so
 * changing it takes a power cycle as well as a deploy.
 */
public class TalonFXFusedCANcoderPositionMechanismIO implements PositionMechanismIO {
  private final TalonFX m_motor;
  private final CANcoder m_encoder;

  /** Held so the followers live as long as this does. Nothing else reads them. */
  private final List<TalonFX> m_followers = new ArrayList<>();

  /** What the motor moves in simulation. Empty on the robot, where it moves the real thing. */
  private Optional<TalonFXMechanismSim> m_sim = Optional.empty();

  private final StatusSignal<Angle> m_position;
  private final StatusSignal<AngularVelocity> m_angularVelocity;

  private final DoubleFunction<ControlRequest> m_positionControl;
  private final VoltageOut m_voltage = new VoltageOut(0);
  private final TorqueCurrentFOC m_current = new TorqueCurrentFOC(0);

  /**
   * Everything the motor was told about the mechanism. The travel limits never have to move, since the
   * position the motor compares them with is already zeroed.
   */
  private final TalonFXConfiguration m_config;

  /** What the CANcoder was taking off its reading once it had been configured. */
  private final Distance m_configuredZeroOffset;

  private final double m_metersPerRotation;

  /**
   * @param motorId the TalonFX's CAN id
   * @param encoderId the CANcoder's CAN id
   * @param bus the bus both devices are on
   * @param travelPerRotation how far the mechanism moves for one rotation of the output, which for a
   *     drum or a pinion is its circumference. Multiplied by the number of stages for a cascading
   *     elevator measured at its carriage. Always positive: a mechanism that runs backwards wants the
   *     motor inverted in {@code motorConfig}, and the CANcoder reversed in {@code encoderConfig}
   * @param motorConfig how the mechanism is geared and limited, in rotations of the output. The gearing
   *     is in two parts here: {@code RotorToSensorRatio} up to the CANcoder, and
   *     {@code SensorToMechanismRatio} from there to the output. Which CANcoder to read is filled in
   *     from {@code encoderId}
   * @param encoderConfig how the CANcoder is mounted: which way round it counts, and where its one
   *     rotation starts and ends. Its {@code MagnetOffset} is the zero to use until the mechanism has
   *     been zeroed, or 0 to go on using whichever one the CANcoder already has
   */
  public TalonFXFusedCANcoderPositionMechanismIO(
      int motorId,
      int encoderId,
      CANBus bus,
      Distance travelPerRotation,
      TalonFXConfiguration motorConfig,
      CANcoderConfiguration encoderConfig) {
    PhoenixUtil.requireTravelLimits(motorId, motorConfig);
    m_motor = new TalonFX(motorId, bus);
    m_encoder = new CANcoder(encoderId, bus);
    m_metersPerRotation = travelPerRotation.in(Meters);
    PhoenixUtil.configureKeepingZero(m_encoder, encoderConfig);
    m_config = PhoenixUtil.configureFused(m_motor, motorConfig, m_encoder);

    m_position = m_motor.getPosition();
    m_angularVelocity = m_motor.getVelocity();
    m_positionControl = PhoenixUtil.positionControl(m_config);
    m_configuredZeroOffset = Meters.of(PhoenixUtil.getZeroOffset(m_encoder) * metersPerSensorRotation());
  }

  /**
   * Adds a second motor driving the same mechanism, which does whatever this one does from here on.
   * {@link PhoenixUtil#createFollower} says how it is configured.
   *
   * @param port the second motor's CAN id, on the same bus as the first
   * @param alignment whether it is mounted the same way round as the first or facing it
   * @return this, so the motor can be added where the IO is built
   */
  public TalonFXFusedCANcoderPositionMechanismIO withFollower(
      int port, MotorAlignmentValue alignment) {
    m_followers.add(PhoenixUtil.createFollower(m_motor, port, alignment, m_config));
    return this;
  }

  /**
   * Gives the motor something to move in simulation, where there is nothing attached to it.
   *
   * @return this, so the model can be added where the IO is built
   */
  public TalonFXFusedCANcoderPositionMechanismIO withSimModel(MechanismModel model) {
    m_sim = Optional.of(new TalonFXMechanismSim(m_motor, Optional.of(m_encoder), m_config, model));
    return this;
  }

  @Override
  public void updateInputs(PositionMechanismInputsAutoLogged inputs) {
    m_sim.ifPresent(TalonFXMechanismSim::update);
    BaseStatusSignal.refreshAll(m_position, m_angularVelocity);
    // Already zeroed, by the sensor. Nothing to subtract and nothing to remember.
    inputs.currentPosition = Meters.of(m_position.getValue().in(Rotations) * m_metersPerRotation);
    inputs.currentVelocity = MetersPerSecond.of(
        m_angularVelocity.getValue().in(RotationsPerSecond) * m_metersPerRotation);
  }

  @Override
  public void setTargetPosition(Distance position) {
    m_motor.setControl(m_positionControl.apply(position.in(Meters) / m_metersPerRotation));
  }

  @Override
  public Distance zero(Distance home) {
    double reading = m_position.getValue().in(Rotations) * m_config.Feedback.SensorToMechanismRatio;
    double offset = PhoenixUtil.zero(m_encoder, reading, home.in(Meters) / metersPerSensorRotation());
    return Meters.of(offset * metersPerSensorRotation());
  }

  @Override
  public void setZeroOffset(Distance offset) {
    PhoenixUtil.setZeroOffset(m_encoder, offset.in(Meters) / metersPerSensorRotation());
  }

  @Override
  public Distance getConfiguredZeroOffset() {
    return m_configuredZeroOffset;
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

  private double metersPerSensorRotation() {
    return m_metersPerRotation / m_config.Feedback.SensorToMechanismRatio;
  }
}
