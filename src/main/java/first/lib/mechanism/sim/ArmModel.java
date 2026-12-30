package first.lib.mechanism.sim;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/** Something that turns between two stops, such as an arm, a hood or a turret. */
public class ArmModel implements MechanismModel {
  private final SingleJointedArmSim m_arm;

  /**
   * @param reduction motor turns for one turn of the arm
   * @param inertia of the arm about its own axis, and of its motors' rotors through the gearing
   * @param startingAngle where the arm is when it is switched on
   */
  public ArmModel(
      DCMotor motor, double reduction, MomentOfInertia inertia, Angle min, Angle max, Angle startingAngle) {
    m_arm = new SingleJointedArmSim(
        motor,
        reduction,
        inertia.in(KilogramSquareMeters),
        1, // How long it is, which only matters to its weight.
        min.in(Radians),
        max.in(Radians),
        false, // Its weight has already been taken off the voltage, from kG.
        startingAngle.in(Radians));
  }

  @Override
  public void update(Voltage voltage, Time elapsed) {
    m_arm.setInputVoltage(voltage.in(Volts));
    m_arm.update(elapsed.in(Seconds));
  }

  @Override
  public Angle getAngle() {
    return Radians.of(m_arm.getAngle());
  }

  @Override
  public AngularVelocity getAngularVelocity() {
    return RadiansPerSecond.of(m_arm.getVelocity());
  }
}
