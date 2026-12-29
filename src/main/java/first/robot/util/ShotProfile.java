package first.robot.util;

import static first.robot.util.ShotProfileTable.row;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

import first.lib.util.InterpolatingMeasureTreeMap;

/**
 * The empirical tuning for one way of shooting: how long fuel is in the air at a given range, and
 * what the hood and flywheel should do to put it there.
 *
 * <p>Separating this from {@link ShotCalculationUtil} keeps the tables as data and the trajectory
 * solving as behaviour, so a second way of shooting, such as passing, is a new profile rather than a
 * change to the solver.
 *
 * <p>The tables are declared as a {@link ShotProfileTable}, one row per range, and converted into the
 * three curves the solver looks up. That is the form a dashboard edits (see {@link TunableShotProfile})
 * and the form {@link ShotProfileTable#toJava} exports back to, so a tuning session ends as a diff to
 * this file.
 *
 * @param actuationLatency how far ahead of the current state a shot should be aimed, covering the
 *     lag between commanding the mechanisms and fuel actually leaving
 * @param timeOfFlight range to the time fuel spends in the air
 * @param hoodAngle range to hood angle
 * @param flywheelVelocity range to flywheel speed
 */
public record ShotProfile(
    Time actuationLatency,
    InterpolatingMeasureTreeMap<Distance, Time> timeOfFlight,
    InterpolatingMeasureTreeMap<Distance, Angle> hoodAngle,
    InterpolatingMeasureTreeMap<Distance, AngularVelocity> flywheelVelocity) {

  /**
   * Scoring fuel in the hub, as the 2026 robot did at its last event.
   *
   * <p>That robot looked its curves up by the distance along the floor, and each curve had ranges of its
   * own. This table goes by slant range, from the turret up to the hub, with one range for every place
   * where any of the three curves bends. {@code ShotProfileTableTest} holds it to the 2026 numbers.
   */
  public static final ShotProfileTable kScoringTable = ShotProfileTable.of(
      //    range    flight     hood    flywheel
      //       ft         s      deg         rpm
      row(6.85, 0.900, 0.00, 1800.0),
      row(8.24, 0.900, 0.00, 2053.8),
      row(8.40, 0.925, 0.00, 2080.0),
      row(10.10, 1.196, 0.00, 2180.0),
      row(11.45, 1.400, 0.00, 2217.8),
      row(11.90, 1.400, 0.00, 2230.0),
      row(13.75, 1.400, 1.00, 2450.0),
      row(15.64, 1.400, 5.00, 2400.0),
      row(15.94, 1.400, 5.31, 2411.7),
      row(17.56, 1.470, 7.00, 2475.0),
      row(19.25, 1.543, 9.50, 2455.0),
      row(20.57, 1.600, 12.23, 2499.9),
      row(23.39, 1.600, 18.00, 2595.0),
      row(25.35, 1.600, 22.00, 2675.0),
      row(27.31, 1.600, 22.00, 2825.0),
      row(29.28, 1.600, 22.00, 2925.0),
      row(31.26, 1.600, 15.00, 3125.0));

  /**
   * Passing fuel back to the floor on the alliance's own side, by slant range like
   * {@link #kScoringTable} and from the same place.
   */
  public static final ShotProfileTable kPassingTable = ShotProfileTable.of(
      //    range    flight     hood    flywheel
      //       ft         s      deg         rpm
      row(4.15, 0.300, 28.00, 1100.0),
      row(9.07, 0.300, 28.00, 1350.0),
      row(15.04, 0.300, 28.00, 1650.0),
      row(20.03, 0.300, 28.00, 2000.0),
      row(25.02, 0.300, 28.00, 2300.0),
      row(30.02, 0.300, 28.00, 2500.0),
      row(35.02, 0.300, 28.00, 2900.0),
      row(42.01, 0.300, 28.00, 3600.0));

  /** How long the mechanisms take to act on a shot, whichever kind it is. */
  public static final Time kActuationLatency = Seconds.of(0.03);
}
