package first.lib.mechanism.angle;

import static org.wpilib.units.Units.Rotations;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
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
import first.lib.mechanism.sim.MechanismModel;
import first.lib.mechanism.sim.TalonFXMechanismSim;
import first.lib.util.PhoenixUtil;

/**
 * An angle mechanism driven by a TalonFX reading a fused CANcoder, whose zero lives in the
 * CANcoder's {@code MagnetOffset} configuration rather than anywhere in this program.
 *
 * <h2>Why a CANcoder is what makes a stored zero mean anything</h2>
 *
 * <p>A bare TalonFX's integrated sensor is absolute only within one <em>rotor</em> rotation. Behind
 * a reduction that is a fraction of a degree of mechanism travel, and the turn count is gone at the
 * next power cycle -- so no stored number can put the frame back, however it is stored. A CANcoder
 * on the mechanism side is absolute over the mechanism's own rotation, which is what lets a zero
 * found yesterday still be true tomorrow. That is the reason this class exists alongside
 * {@link TalonFXAngleMechanismIO}, which can only hold a zero until the robot is switched off.
 *
 * <h2>Why the configuration, and not a field</h2>
 *
 * <p>{@code MagnetOffset} is added to the CANcoder's reported position inside the sensor, so the
 * position this IO reads is already zeroed and {@link #updateInputs} has no arithmetic to do and
 * nothing to remember. The device is then the single source of truth: {@link #zero} reads the
 * offset back off it rather than from a copy here that could disagree with it. Both of those cost a
 * blocking CAN round trip, which is why they happen when someone presses a button or when the robot
 * boots, and never in a loop.
 *
 * <p>Two things about {@code MagnetOffset} are worth knowing. It only reaches one rotation either way,
 * and past that it lands somewhere else entirely, so {@link PhoenixUtil#zero} keeps it to the part
 * within one rotation and clears any whole ones separately. And it only comes in steps of 1/4096 of a
 * rotation, so the zero the sensor keeps can sit up to about 0.04 degrees from the one asked for.
 * Putting back what {@link #zero} returned, as every boot does, lands on the same step again.
 *
 * <p>One caveat worth knowing on the field: the TalonFX's fused position tracks the rotor between
 * syncs with the CANcoder, so a freshly trimmed offset lands as the two re-sync rather than on the
 * instant. The offset {@link #zero} returns is right regardless -- it is computed from the trim,
 * not read back after it -- so what gets stored is correct even if the reported position takes a
 * moment to agree.
 *
 * <h2>What it reads when it is switched on</h2>
 *
 * <p>The CANcoder knows where it is within one rotation, but not which rotation that is.
 * {@code AbsoluteSensorDiscontinuityPoint} settles it, by saying where the rotation ends: 0.5, unless
 * configured otherwise, for half a rotation either side of zero. It belongs in the middle of wherever
 * the mechanism cannot go, which is half a rotation past the middle of where it can. The CANcoder only
 * looks at it when it powers up, so changing it takes a power cycle as well as a deploy.
 */
public class TalonFXFusedCANcoderAngleMechanismIO implements AngleMechanismIO {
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
   * angle the motor compares them with is already zeroed.
   */
  private final TalonFXConfiguration m_config;

  /** What the CANcoder was taking off its reading once it had been configured. */
  private final Angle m_configuredZeroOffset;

  /**
   * @param motorId the TalonFX's CAN id
   * @param encoderId the CANcoder's CAN id
   * @param bus the bus both devices are on
   * @param motorConfig how the mechanism is geared and limited, in rotations of the output. The gearing
   *     is in two parts here: {@code RotorToSensorRatio} up to the CANcoder, and
   *     {@code SensorToMechanismRatio} from there to the output. Which CANcoder to read is filled in
   *     from {@code encoderId}
   * @param encoderConfig how the CANcoder is mounted: which way round it counts, and where its one
   *     rotation starts and ends. Its {@code MagnetOffset} is the zero to use until the mechanism has
   *     been zeroed, or 0 to go on using whichever one the CANcoder already has
   */
  public TalonFXFusedCANcoderAngleMechanismIO(
      int motorId,
      int encoderId,
      CANBus bus,
      TalonFXConfiguration motorConfig,
      CANcoderConfiguration encoderConfig) {
    this(motorId, encoderId, bus, motorConfig, Optional.of(encoderConfig));
  }

  /**
   * For a CANcoder that is already configured, in Phoenix Tuner say, and whose configuration is not known
   * here. It is left entirely as it is.
   *
   * @param motorConfig as for the other constructor
   */
  public TalonFXFusedCANcoderAngleMechanismIO(
      int motorId, int encoderId, CANBus bus, TalonFXConfiguration motorConfig) {
    this(motorId, encoderId, bus, motorConfig, Optional.empty());
  }

  private TalonFXFusedCANcoderAngleMechanismIO(
      int motorId,
      int encoderId,
      CANBus bus,
      TalonFXConfiguration motorConfig,
      Optional<CANcoderConfiguration> encoderConfig) {
    PhoenixUtil.requireTravelLimits(motorId, motorConfig);
    m_motor = new TalonFX(motorId, bus);
    m_encoder = new CANcoder(encoderId, bus);
    encoderConfig.ifPresent(config -> PhoenixUtil.configureKeepingZero(m_encoder, config));
    m_config = PhoenixUtil.configureFused(m_motor, motorConfig, m_encoder);

    m_position = m_motor.getPosition();
    m_angularVelocity = m_motor.getVelocity();
    m_positionControl = PhoenixUtil.positionControl(m_config);
    m_configuredZeroOffset = Rotations.of(
        PhoenixUtil.getZeroOffset(m_encoder) / m_config.Feedback.SensorToMechanismRatio);
  }

  /**
   * Adds a second motor driving the same mechanism, which does whatever this one does from here on.
   * {@link PhoenixUtil#createFollower} says how it is configured.
   *
   * @param port the second motor's CAN id, on the same bus as the first
   * @param alignment whether it is mounted the same way round as the first or facing it
   * @return this, so the motor can be added where the IO is built
   */
  public TalonFXFusedCANcoderAngleMechanismIO withFollower(int port, MotorAlignmentValue alignment) {
    m_followers.add(PhoenixUtil.createFollower(m_motor, port, alignment, m_config));
    return this;
  }

  /**
   * Gives the motor something to move in simulation, where there is nothing attached to it.
   *
   * @return this, so the model can be added where the IO is built
   */
  public TalonFXFusedCANcoderAngleMechanismIO withSimModel(MechanismModel model) {
    m_sim = Optional.of(new TalonFXMechanismSim(m_motor, Optional.of(m_encoder), m_config, model));
    return this;
  }

  @Override
  public void updateInputs(AngleMechanismInputsAutoLogged inputs) {
    m_sim.ifPresent(TalonFXMechanismSim::update);
    BaseStatusSignal.refreshAll(m_position, m_angularVelocity);
    // Already zeroed, by the sensor. Nothing to subtract and nothing to remember.
    inputs.currentAngle = m_position.getValue();
    inputs.currentAngularVelocity = m_angularVelocity.getValue();
  }

  @Override
  public void setTargetAngle(Angle angle) {
    m_motor.setControl(m_positionControl.apply(angle.in(Rotations)));
  }

  @Override
  public Angle zero(Angle home) {
    double offset = PhoenixUtil.zero(
        m_encoder, toSensorRotations(m_position.getValue()), toSensorRotations(home));
    return Rotations.of(offset / m_config.Feedback.SensorToMechanismRatio);
  }

  @Override
  public void setZeroOffset(Angle offset) {
    PhoenixUtil.setZeroOffset(m_encoder, toSensorRotations(offset));
  }

  @Override
  public Angle getConfiguredZeroOffset() {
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

  /**
   * What {@code MagnetOffset} is measured in, while every angle crossing this interface is the
   * mechanism's. They are the same for a CANcoder on the mechanism's own output, which is the usual way
   * to mount it.
   */
  private double toSensorRotations(Angle angle) {
    return angle.in(Rotations) * m_config.Feedback.SensorToMechanismRatio;
  }
}
