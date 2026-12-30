package first.lib.mechanism.sim;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/**
 * Something that turns for ever, such as a flywheel or a roller. A {@link DCMotorSim} rather than a
 * {@code FlywheelSim}, which does not say how far it has turned.
 */
public class FlywheelModel implements MechanismModel {
  private final DCMotorSim m_wheel;

  /**
   * @param reduction motor turns for one turn of the wheel
   * @param inertia of the wheel about its own axis, and of its motors' rotors through the gearing
   */
  public FlywheelModel(DCMotor motor, double reduction, MomentOfInertia inertia) {
    m_wheel = new DCMotorSim(
        Models.angularPositionFromPhysicalConstants(motor, inertia.in(KilogramSquareMeters), reduction), motor);
  }

  @Override
  public void update(Voltage voltage, Time elapsed) {
    m_wheel.setInputVoltage(voltage.in(Volts));
    m_wheel.update(elapsed.in(Seconds));
  }

  @Override
  public Angle getAngle() {
    return Radians.of(m_wheel.getAngularPosition());
  }

  @Override
  public AngularVelocity getAngularVelocity() {
    return RadiansPerSecond.of(m_wheel.getAngularVelocity());
  }
}
