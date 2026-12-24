package first.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;

import first.robot.mechanism.drive.DriveHeadingController;

/**
 * Pins which way the robot goes when a driver pushes the stick, in the field's own frame.
 *
 * <p>Asserted on the field rather than on the robot because that is where the mistake shows: field
 * coordinates run the same way for both alliances, so a mapper that ignores the alliance is right for
 * blue, and sends a red robot at its own drivers.
 */
class SwerveInputStreamTest {
  private static final double kEpsilon = 1e-9;
  private static final double kFullSpeed = Constants.DriveConstants.kMaxLinearVelocity.baseUnitMagnitude();

  /** Not a multiple of 90 degrees, so a swapped axis or a missed rotation cannot cancel out. */
  private static final Rotation2d kHeading = Rotation2d.fromDegrees(35);

  @BeforeAll
  static void initializeHal() {
    HAL.initialize();
  }

  @AfterEach
  void clearAlliance() {
    setAlliance(AllianceStationID.UNKNOWN);
  }

  private static void setAlliance(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  private static SwerveInputStream stream(double forward, double left, double rotate) {
    return SwerveInputStream.of(
        () -> new Pose2d(8.0, 4.0, kHeading),
        new DriveHeadingController(
            Constants.DriveConstants.kMaxAngularVelocity, "Test/SwerveInputStream"),
        () -> forward, () -> left, () -> rotate);
  }

  /** What the robot would do on the field, given what it is told to do in its own frame. */
  private static ChassisVelocities onField(ChassisVelocities robotRelative) {
    return robotRelative.toFieldRelative(kHeading);
  }

  private static void assertVelocity(double vx, double vy, ChassisVelocities actual) {
    assertEquals(vx, actual.vx, kEpsilon, "field X");
    assertEquals(vy, actual.vy, kEpsilon, "field Y");
  }

  @Test
  void theDeadbandIsAShareOfTheSticksTravel() {
    assertEquals(0.0, SwerveInputStream.applyControllerStickMapping(0.05, 0.05), kEpsilon);
    assertEquals(0.0, SwerveInputStream.applyControllerStickMapping(-0.05, 0.05), kEpsilon);

    // Past it the robot moves, gently at first, and full stick is still full speed. A controller reads
    // negative for forward and left.
    double justPast = SwerveInputStream.applyControllerStickMapping(-0.10, 0.05);
    assertTrue(justPast > 0 && justPast < 0.01, "got " + justPast);
    assertEquals(1.0, SwerveInputStream.applyControllerStickMapping(-1.0, 0.05), kEpsilon);
    assertEquals(-1.0, SwerveInputStream.applyControllerStickMapping(1.0, 0.05), kEpsilon);
  }

  @Test
  void forwardDrivesABlueRobotAwayFromTheBlueWall() {
    setAlliance(AllianceStationID.BLUE_1);

    assertVelocity(kFullSpeed, 0, onField(stream(1, 0, 0).getNormalDriveSupplier().get()));
    assertVelocity(0, kFullSpeed, onField(stream(0, 1, 0).getNormalDriveSupplier().get()));
  }

  @Test
  void forwardDrivesARedRobotAwayFromTheRedWall() {
    setAlliance(AllianceStationID.RED_1);

    assertVelocity(-kFullSpeed, 0, onField(stream(1, 0, 0).getNormalDriveSupplier().get()));
    assertVelocity(0, -kFullSpeed, onField(stream(0, 1, 0).getNormalDriveSupplier().get()));
  }

  @Test
  void drivesAsBlueUntilTheAllianceIsKnown() {
    assertVelocity(kFullSpeed, 0, onField(stream(1, 0, 0).getNormalDriveSupplier().get()));
  }

  @Test
  void theAllianceIsReadEveryCycle() {
    var drive = stream(1, 0, 0).getNormalDriveSupplier();
    assertVelocity(kFullSpeed, 0, onField(drive.get()));

    // The opmode, and this stream with it, can be built before the driver station has connected.
    setAlliance(AllianceStationID.RED_1);
    assertVelocity(-kFullSpeed, 0, onField(drive.get()));
  }

  @Test
  void turningIsTheSameWayRoundForBothAlliances() {
    setAlliance(AllianceStationID.BLUE_1);
    double blue = stream(0, 0, 0.5).getNormalDriveSupplier().get().omega;
    setAlliance(AllianceStationID.RED_1);
    double red = stream(0, 0, 0.5).getNormalDriveSupplier().get().omega;

    assertEquals(Constants.DriveConstants.kMaxAngularVelocity.baseUnitMagnitude() / 2, blue, kEpsilon);
    assertEquals(blue, red, kEpsilon);
  }

  @Test
  void aHeldHeadingIsAFieldHeadingWhicheverAllianceIsDriving() {
    setAlliance(AllianceStationID.RED_1);
    ChassisVelocities velocities = stream(1, 0, 0)
        .getHeadingLockedDriveSupplier(() -> kHeading).get();

    // Already facing the target, so nothing to correct: only the driver's translation is flipped.
    assertEquals(0.0, velocities.omega, kEpsilon);
    assertVelocity(-kFullSpeed, 0, onField(velocities));
  }
}
