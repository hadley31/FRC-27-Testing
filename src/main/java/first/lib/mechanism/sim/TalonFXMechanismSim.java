package first.lib.mechanism.sim;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.Optional;

import org.wpilib.math.system.DCMotor;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Time;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.lib.util.PhoenixUtil;

/** Has a simulated Talon, and the CANcoder it reads if there is one, move a {@link MechanismModel}. */
public class TalonFXMechanismSim {
  private static final Time kLoopPeriod = Seconds.of(0.02);
  /** One of them however many the mechanism has, since the gains are what each one of them draws. */
  private static final DCMotor kMotor = DCMotor.getKrakenX60Foc(1);

  private final TalonFXSimState m_motor;
  private final Optional<CANcoderSimState> m_encoder;
  private final double m_encoderRatio;
  private final double m_rotorRatio;
  private final Slot0Configs m_gains;
  private final MechanismModel m_model;
  /** The motor counts from here, since it cannot tell where it was switched on. */
  private final Angle m_startingAngle;

  public TalonFXMechanismSim(
      TalonFX motor, Optional<CANcoder> encoder, TalonFXConfiguration config, MechanismModel model) {
    m_motor = PhoenixUtil.simStateOf(motor, config);
    m_encoder = encoder.map(PhoenixUtil::simStateOf);
    m_encoderRatio = config.Feedback.SensorToMechanismRatio;
    m_rotorRatio = config.Feedback.RotorToSensorRatio * m_encoderRatio;
    m_gains = config.Slot0;
    m_model = model;
    m_startingAngle = model.getAngle();
  }

  /** Moves the mechanism on by a loop, and tells the motor and the CANcoder where that left them. */
  public void update() {
    // Always 12 V, unless it is changed in the simulator.
    m_motor.setSupplyVoltage(RobotController.getMeasureBatteryVoltage());
    m_model.update(Volts.of(afterLosses(m_motor.getMotorVoltage())), kLoopPeriod);

    var angle = m_model.getAngle();
    var angularVelocity = m_model.getAngularVelocity();
    m_motor.setRawRotorPosition(angle.minus(m_startingAngle).times(m_rotorRatio));
    m_motor.setRotorVelocity(angularVelocity.times(m_rotorRatio));
    m_encoder.ifPresent(encoder -> {
      encoder.setRawPosition(angle.times(m_encoderRatio));
      encoder.setVelocity(angularVelocity.times(m_encoderRatio));
    });
  }

  /**
   * What is remaining of the motor's voltage to move the mechanism with, once friction and weight have had
   * their share. The feedforward in the code is taken to be right about how much that is, in amps.
   */
  private double afterLosses(double volts) {
    double gravity = m_gains.kG;
    if (m_gains.GravityType == GravityTypeValue.Arm_Cosine) {
      var fromLevel = m_model.getAngle().plus(Rotations.of(m_gains.GravityArmPositionOffset));
      gravity *= Math.cos(fromLevel.in(Radians));
    }
    double drag = m_gains.kV * m_model.getAngularVelocity().in(RotationsPerSecond);
    double remaining = volts - (gravity + drag) * kMotor.R;

    // Friction only ever holds a mechanism back, so it can use up what is remaining but not turn it round.
    return Math.copySign(Math.max(0, Math.abs(remaining) - m_gains.kS * kMotor.R), remaining);
  }
}
