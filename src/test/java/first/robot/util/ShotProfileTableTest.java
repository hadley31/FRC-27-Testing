package first.robot.util;

import static first.robot.util.ShotProfileTable.row;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Feet;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.function.ToDoubleFunction;
import java.util.regex.Pattern;

import org.junit.jupiter.api.Test;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.units.measure.Distance;

/**
 * Covers the trust boundary between a dashboard and the shooter.
 *
 * <p>Everything a dashboard sends arrives as four loose arrays of doubles, so {@link
 * ShotProfileTable#validate} is the only thing standing between a half-finished edit and a shot
 * solution. Each rejection case below is a way that fails quietly if it is not caught: a row silently
 * disappearing, a lead computed in the wrong direction, a {@code NaN} handed to a mechanism.
 */
class ShotProfileTableTest {
  private static final ShotProfileTable kTable = ShotProfileTable.of(
      row(10.0, 1.0, 5.0, 1000.0),
      row(20.0, 2.0, 15.0, 2000.0));

  private static ShotProfileTable.Result validate(
      double[] distances, double[] flight, double[] hood, double[] flywheel) {
    return ShotProfileTable.validate(distances, flight, hood, flywheel);
  }

  private static ShotProfileTable.Result validateWithDistances(double... distances) {
    int rows = distances.length;
    return validate(distances, new double[rows], new double[rows], new double[rows]);
  }

  // MARK: - Rejections

  @Test
  void columnsOfDifferentLengthsAreRejected() {
    // The four columns are separate NT topics, so a dashboard adding a row is routinely observed
    // part-way through. This has to be a rejection, not a crash and not a silently truncated table.
    var result = validate(
        new double[] {10, 20, 30},
        new double[] {1, 2},
        new double[] {5, 10, 15},
        new double[] {1000, 2000, 3000});

    assertFalse(result.isAccepted());
    assertTrue(
        result.rejection().contains("column lengths disagree"),
        "the reason is shown to whoever is tuning, got: " + result.rejection());
  }

  @Test
  void aTableOfOneRowIsRejected() {
    // One row interpolates to the same shot at every range on the field.
    var result = validateWithDistances(10.0);

    assertFalse(result.isAccepted());
    assertTrue(result.rejection().contains("at least 2 rows"), result.rejection());
  }

  @Test
  void anEmptyTableIsRejected() {
    assertFalse(validateWithDistances().isAccepted());
  }

  @Test
  void duplicateRangesAreRejected() {
    // Two rows at one range collapse into one inside the interpolating map, so a row would vanish
    // from under the dashboard with nothing to show it had.
    var result = validateWithDistances(10.0, 10.0, 20.0);

    assertFalse(result.isAccepted());
    assertTrue(result.rejection().contains("strictly increase"), result.rejection());
  }

  @Test
  void outOfOrderRangesAreRejected() {
    var result = validateWithDistances(10.0, 30.0, 20.0);

    assertFalse(result.isAccepted());
    assertTrue(result.rejection().contains("strictly increase"), result.rejection());
  }

  @Test
  void nonFiniteValuesAreRejected() {
    assertFalse(validateWithDistances(10.0, Double.NaN).isAccepted());
    assertFalse(validateWithDistances(10.0, Double.POSITIVE_INFINITY).isAccepted());
    assertFalse(
        validate(
            new double[] {10, 20},
            new double[] {1, Double.NaN},
            new double[] {5, 10},
            new double[] {1000, 2000})
            .isAccepted(),
        "a NaN flight time would be commanded into the lead calculation");
    assertFalse(
        validate(
            new double[] {10, 20},
            new double[] {1, 2},
            new double[] {5, 10},
            new double[] {1000, Double.NaN})
            .isAccepted(),
        "a NaN flywheel speed would be commanded straight to the mechanism");
  }

  @Test
  void negativeRangesAndFlightTimesAreRejected() {
    assertFalse(validateWithDistances(-5.0, 10.0).isAccepted());

    var result = validate(
        new double[] {10, 20},
        new double[] {1, -2},
        new double[] {5, 10},
        new double[] {1000, 2000});

    assertFalse(result.isAccepted());
    assertTrue(
        result.rejection().contains("negative flight time"),
        "a negative flight time leads the shot the wrong way: " + result.rejection());
  }

  @Test
  void physicallyOddButOrderedValuesAreAccepted() {
    // Deliberately permissive: a hood angle that decreases with range, or a range far past anything
    // the robot can shoot, is a legitimate experiment. Mechanism limits are the mechanisms' job.
    var result = validate(
        new double[] {1, 500},
        new double[] {0, 12},
        new double[] {-45, -90},
        new double[] {9000, 10});

    assertTrue(result.isAccepted(), result.rejection());
  }

  @Test
  void aTableDeclaredInSourceIsHeldToTheSameRules() {
    // A range typed out of order in ShotProfile should fail at class initialization, not produce a
    // table that quietly interpolates the wrong way.
    assertThrows(
        IllegalArgumentException.class,
        () -> ShotProfileTable.of(row(20.0, 1.0, 5.0, 1000.0), row(10.0, 2.0, 15.0, 2000.0)));
  }

  // MARK: - Acceptance

  @Test
  void anAcceptedSnapshotKeepsRowsPairedAndInOrder() {
    var result = validate(
        new double[] {10, 20},
        new double[] {1, 2},
        new double[] {5, 15},
        new double[] {1000, 2000});

    var table = result.table().orElseThrow();

    assertEquals("", result.rejection());
    assertEquals(2, table.rows().size());
    assertEquals(row(10.0, 1.0, 5.0, 1000.0), table.rows().get(0));
    assertEquals(row(20.0, 2.0, 15.0, 2000.0), table.rows().get(1));
  }

  @Test
  void columnsRoundTripThroughATable() {
    // These are exactly the arrays published as the dashboard's defaults, so they have to come back
    // out in the same order they went in.
    assertArrayEqualsExactly(new double[] {10, 20}, kTable.distanceColumn());
    assertArrayEqualsExactly(new double[] {1, 2}, kTable.timeOfFlightColumn());
    assertArrayEqualsExactly(new double[] {5, 15}, kTable.hoodAngleColumn());
    assertArrayEqualsExactly(new double[] {1000, 2000}, kTable.flywheelColumn());
  }

  // MARK: - Conversion to a profile

  @Test
  void toProfileInterpolatesBetweenRows() {
    var profile = kTable.toProfile(Seconds.of(0.03));

    assertEquals(0.03, profile.actuationLatency().in(Seconds), 1e-12);
    assertEquals(1.5, profile.timeOfFlight().get(Feet.of(15)).in(Seconds), 1e-9);
    assertEquals(10.0, profile.hoodAngle().get(Feet.of(15)).in(Degrees), 1e-9);
    assertEquals(1500.0, profile.flywheelVelocity().get(Feet.of(15)).in(RPM), 1e-9);
  }

  @Test
  void toProfileClampsOutsideTheTable() {
    var profile = kTable.toProfile(Seconds.of(0.03));

    assertEquals(1000.0, profile.flywheelVelocity().get(Feet.of(2)).in(RPM), 1e-9);
    assertEquals(2000.0, profile.flywheelVelocity().get(Feet.of(200)).in(RPM), 1e-9);
  }

  @Test
  void applyToRewritesAProfileThroughReferencesTakenBeforehand() {
    // This is the whole mechanism behind live tuning: a command that already holds the profile, or one
    // of its curves, picks up an edited table on its next lookup without being handed a new object.
    var profile = kTable.toProfile(Seconds.of(0.03));
    var heldProfile = profile;
    var heldFlywheelCurve = profile.flywheelVelocity();

    ShotProfileTable.of(
        row(10.0, 1.0, 5.0, 3000.0),
        row(20.0, 2.0, 15.0, 4000.0))
        .applyTo(profile);

    assertEquals(3500.0, heldProfile.flywheelVelocity().get(Feet.of(15)).in(RPM), 1e-9);
    assertEquals(3500.0, heldFlywheelCurve.get(Feet.of(15)).in(RPM), 1e-9);
  }

  @Test
  void applyToRemovesRangesTheNewTableDoesNotHave() {
    var profile = ShotProfileTable.of(
        row(10.0, 1.0, 5.0, 1000.0),
        row(15.0, 1.0, 5.0, 1900.0),
        row(20.0, 2.0, 15.0, 2000.0))
        .toProfile(Seconds.of(0.03));

    kTable.applyTo(profile);

    // 1900 at 15 ft was a real point; dropping that row must put 15 ft back on the straight line.
    assertEquals(1500.0, profile.flywheelVelocity().get(Feet.of(15)).in(RPM), 1e-9);
  }

  // MARK: - Export back into source

  @Test
  void theCommittedTableSurvivesAnExportImportRoundTrip() {
    // The export is how a tuning session ends, so it has to be complete, ordered, and printed at a
    // precision that reads back as the same table.
    assertEquals(ShotProfile.kScoringTable, reimport(ShotProfile.kScoringTable.toJava()));
  }

  @Test
  void theExportNamesTheFactoryItIsPastedInto() {
    assertTrue(ShotProfile.kScoringTable.toJava().startsWith("ShotProfileTable.of("));
    assertTrue(ShotProfile.kScoringTable.toJava().trim().endsWith(");"));
  }

  // MARK: - The committed tables

  // The 2026 robot's, exactly as its code had them: range along the floor, then the value there.

  private static final double[][] kFlightSeconds2026 = {
      {feet(6.7), 0.9}, {feet(10.4), 1.4}, {feet(15.2), 1.4}, {feet(20), 1.6}};
  private static final double[][] kHoodDegrees2026 = {
      {1.4896, 0}, {2.0992, 0}, {2.7088, 0}, {3.3184, 0}, {3.928, 1}, {4.5376, 5}, {5.1472, 7},
      {5.6806, 9.5}, {6.976, 18}, {7.5856, 22}, {8.1952, 22}, {8.8048, 22}, {9.4144, 15}};
  private static final double[][] kFlywheelRpm2026 = {
      {1.4896, 1800}, {2.0992, 2080}, {2.7088, 2180}, {3.3184, 2230}, {3.928, 2450}, {4.5376, 2400},
      {5.1472, 2475}, {5.6806, 2455}, {6.976, 2595}, {7.5856, 2675}, {8.1952, 2825}, {8.8048, 2925},
      {9.4144, 3125}};
  private static final double[][] kPassFlywheelRpm2026 = {
      {feet(4), 1100}, {feet(9), 1350}, {feet(15), 1650}, {feet(20), 2000}, {feet(25), 2300},
      {feet(30), 2500}, {feet(35), 2900}, {feet(42), 3600}};

  @Test
  void theScoringTableIsThe2026Robots() {
    var profile = ShotProfile.kScoringTable.toProfile(ShotProfile.kActuationLatency);
    double height = FieldConstants.getHubPosition3d().getZ();

    assertFollows(kFlightSeconds2026, height, 0.005, r -> profile.timeOfFlight().get(r).in(Seconds));
    assertFollows(kHoodDegrees2026, height, 0.05, r -> profile.hoodAngle().get(r).in(Degrees));
    assertFollows(kFlywheelRpm2026, height, 5, r -> profile.flywheelVelocity().get(r).in(RPM));
  }

  @Test
  void thePassingTableIsThe2026Robots() {
    var profile = ShotProfile.kPassingTable.toProfile(ShotProfile.kActuationLatency);

    assertFollows(
        new double[][] {{feet(4), 0.3}, {feet(42), 0.3}}, 0.0, 1e-9,
        r -> profile.timeOfFlight().get(r).in(Seconds));
    assertFollows(
        new double[][] {{feet(4), 28}, {feet(42), 28}}, 0.0, 1e-9,
        r -> profile.hoodAngle().get(r).in(Degrees));
    assertFollows(kPassFlywheelRpm2026, 0.0, 5, r -> profile.flywheelVelocity().get(r).in(RPM));
  }

  /** Compares the two every few centimetres, between the 2026 points as well as at them. */
  private static void assertFollows(
      double[][] points2026, double targetHeight, double tolerance, ToDoubleFunction<Distance> actual) {
    var curve = new InterpolatingDoubleTreeMap();
    for (double[] point : points2026) {
      curve.put(point[0], point[1]);
    }

    double turretHeight = Constants.RobotGeometryConstants.kRobotToTurret3d.getZ();
    double farthest = points2026[points2026.length - 1][0];
    for (double ground = points2026[0][0]; ground <= farthest; ground += 0.05) {
      double slant = Math.hypot(ground, targetHeight - turretHeight);
      assertEquals(
          curve.get(ground), actual.applyAsDouble(Meters.of(slant)), tolerance, ground + " m away");
    }
  }

  private static double feet(double feet) {
    return Feet.of(feet).in(Meters);
  }

  private static void assertArrayEqualsExactly(double[] expected, double[] actual) {
    assertEquals(expected.length, actual.length);

    for (int i = 0; i < expected.length; i++) {
      assertEquals(expected[i], actual[i], 1e-12, "element " + i);
    }
  }

  /** Reads an export back, the way a person pasting it into {@link ShotProfile} does. */
  private static ShotProfileTable reimport(String java) {
    var pattern = Pattern.compile(
        "row\\(\\s*(-?[\\d.]+),\\s*(-?[\\d.]+),\\s*(-?[\\d.]+),\\s*(-?[\\d.]+)\\)");
    var matcher = pattern.matcher(java);
    var rows = new ArrayList<ShotProfileTable.Row>();

    while (matcher.find()) {
      rows.add(row(
          Double.parseDouble(matcher.group(1)),
          Double.parseDouble(matcher.group(2)),
          Double.parseDouble(matcher.group(3)),
          Double.parseDouble(matcher.group(4))));
    }

    return ShotProfileTable.of(rows.toArray(ShotProfileTable.Row[]::new));
  }
}
