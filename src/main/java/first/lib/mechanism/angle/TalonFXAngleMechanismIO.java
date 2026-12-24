package first.lib.mechanism.angle;

import static org.wpilib.units.Units.Rotations;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;

import first.lib.util.PhoenixUtil;
import first.lib.mechanism.Gains;

public class TalonFXAngleMechanismIO implements AngleMechanismIO {
  private final TalonFX m_motor;
  private final StatusSignal<Angle> m_position;
  private final StatusSignal<AngularVelocity> m_angularVelocity;

  private final PositionTorqueCurrentFOC m_control;

  /** Everything the motor was told about the mechanism, with travel limits in the zeroed frame. */
  private final TalonFXConfiguration m_config;

  /**
   * The rotor reading that counts as zero.
   *
   * <p>Kept and applied in software rather than seeded into the Talon with {@code setPosition}, which
   * keeps the offset in one place: a seeded encoder would disagree with the stored number the moment
   * the Talon rebooted and came back up at whatever it was reading. The travel limits are the one
   * thing the Talon has to enforce for itself, so they are moved to match; see
   * {@link #applyTravelLimits}.
   *
   * <p>Gravity compensation is not moved. An {@code Arm_Cosine} kG works from the raw reading, so it is
   * only right while this is zero. A mechanism that needs one wants an absolute encoder, whose reading
   * is already zeroed: see {@link TalonFXFusedCANcoderAngleMechanismIO}.
   */
  private Angle m_zeroOffset = Rotations.of(0);

  /**
   * @param config how the mechanism is geared and limited. Required rather than optional, because a
   *     motor left on factory settings measures rotor turns and has no idea where to stop
   */
  public TalonFXAngleMechanismIO(int port, CANBus bus, TalonFXConfiguration config) {
    m_motor = new TalonFX(port, bus);
    m_config = config;
    PhoenixUtil.tryUntilOk(() -> m_motor.getConfigurator().apply(m_config));

    m_position = m_motor.getPosition();
    m_angularVelocity = m_motor.getVelocity();
    m_control = new PositionTorqueCurrentFOC(0);
  }

  @Override
  public void updateInputs(AngleMechanismInputsAutoLogged inputs) {
    BaseStatusSignal.refreshAll(m_position, m_angularVelocity);
    // The angle is reported in the zeroed frame; the velocity needs no offset, since moving the frame
    // does not change how fast the rotor is turning.
    inputs.currentAngle = m_position.getValue().minus(m_zeroOffset);
    inputs.currentAngularVelocity = m_angularVelocity.getValue();
  }

  @Override
  public void setTargetAngle(Angle angle) {
    m_motor.setControl(m_control.withPosition(angle.plus(m_zeroOffset)));
  }

  @Override
  public Angle zero() {
    // The signal as refreshed by the last updateInputs, which is this loop's: refreshing again here
    // would be a second CAN read for a value already in hand.
    setZeroOffset(m_position.getValue());
    return m_zeroOffset;
  }

  @Override
  public void setZeroOffset(Angle offset) {
    m_zeroOffset = offset;
    applyTravelLimits();
  }

  /**
   * Moves the Talon's travel limits to where they belong for the current zero.
   *
   * <p>The Talon compares them with its own raw reading, which knows nothing of the zero kept here, so
   * the limits have to be handed over in that frame. It is a blocking CAN write, which is fine for
   * what causes one: the robot booting, or somebody pressing the zero button.
   */
  private void applyTravelLimits() {
    SoftwareLimitSwitchConfigs limits = m_config.SoftwareLimitSwitch;
    if (!limits.ForwardSoftLimitEnable && !limits.ReverseSoftLimitEnable) {
      return;
    }

    double offset = m_zeroOffset.in(Rotations);
    var rawLimits = limits.clone()
        .withForwardSoftLimitThreshold(limits.ForwardSoftLimitThreshold + offset)
        .withReverseSoftLimitThreshold(limits.ReverseSoftLimitThreshold + offset);
    PhoenixUtil.tryUntilOk(() -> m_motor.getConfigurator().apply(rawLimits));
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
