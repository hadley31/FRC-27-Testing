package first.lib.mechanism.sim;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/** Something that slides between two stops, such as an elevator. */
public class ElevatorModel implements MechanismModel {
  private final ElevatorSim m_elevator;
  private final double m_metersPerRotation;

  /**
   * @param reduction motor turns for one turn of the drum
   * @param travelPerRotation how far the elevator goes for one turn of the drum, as its IO is given
   * @param mass of what moves, and of its motors' rotors through the gearing
   * @param startingPosition where the elevator is when it is switched on
   */
  public ElevatorModel(
      DCMotor motor,
      double reduction,
      Distance travelPerRotation,
      Mass mass,
      Distance min,
      Distance max,
      Distance startingPosition) {
    m_metersPerRotation = travelPerRotation.in(Meters);
    m_elevator = new ElevatorSim(
        motor,
        reduction,
        mass.in(Kilograms),
        m_metersPerRotation / (2 * Math.PI),
        min.in(Meters),
        max.in(Meters),
        false, // Its weight has already been taken off the voltage, from kG.
        startingPosition.in(Meters));
  }

  @Override
  public void update(Voltage voltage, Time elapsed) {
    m_elevator.setInputVoltage(voltage.in(Volts));
    m_elevator.update(elapsed.in(Seconds));
  }

  @Override
  public Angle getAngle() {
    return Rotations.of(m_elevator.getPosition() / m_metersPerRotation);
  }

  @Override
  public AngularVelocity getAngularVelocity() {
    return RotationsPerSecond.of(m_elevator.getVelocity() / m_metersPerRotation);
  }
}
