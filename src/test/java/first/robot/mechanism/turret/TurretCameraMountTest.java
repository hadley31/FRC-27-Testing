package first.robot.mechanism.turret;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Seconds;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;

/** Covers where the turret's camera is taken to be, and when it is listened to. */
class TurretCameraMountTest {
  private static final double kEpsilon = 1e-6;

  private double m_seconds = 10;
  private Angle m_turretAngle = Degrees.of(90);
  private final TurretCameraMount m_mount = new TurretCameraMount(() -> m_turretAngle);

  @BeforeEach
  void setClock() {
    RobotController.setTimeSource(() -> (long) (m_seconds * 1e9));
  }

  @AfterEach
  void restoreClock() {
    RobotController.setTimeSource(RobotController::getMonotonicTime);
  }

  private void turnTo(double degrees, double seconds) {
    m_turretAngle = Degrees.of(degrees);
    m_seconds = seconds;
    m_mount.update();
  }

  private static double yawDegrees(Transform3d robotToCamera) {
    return Math.toDegrees(robotToCamera.getRotation().getZ());
  }

  @Test
  void theCameraGoesRoundWithTheTurret() {
    // The turret is 3.75 in behind the middle, 7.25 in left of it and 13.25 in up. The camera is
    // 6.359 in out along the bore from there and 1.792 in above it, tilted up by 24 degrees.
    var ahead = TurretCameraMount.robotToCamera(Degrees.of(0));
    assertEquals(-3.75 + 6.359, ahead.getMeasureX().in(Inches), kEpsilon);
    assertEquals(7.25, ahead.getMeasureY().in(Inches), kEpsilon);
    assertEquals(13.25 + 1.792, ahead.getMeasureZ().in(Inches), kEpsilon);

    var left = TurretCameraMount.robotToCamera(Degrees.of(90));
    assertEquals(-3.75, left.getMeasureX().in(Inches), kEpsilon);
    assertEquals(7.25 + 6.359, left.getMeasureY().in(Inches), kEpsilon);
    assertEquals(13.25 + 1.792, left.getMeasureZ().in(Inches), kEpsilon);
    assertEquals(90, yawDegrees(left), kEpsilon);
    assertEquals(-24, Math.toDegrees(left.getRotation().getY()), kEpsilon);
  }

  @Test
  void anOldFrameIsPlacedByWhereTheTurretWasThen() {
    turnTo(100, 10.00);
    turnTo(110, 10.02);
    turnTo(120, 10.04);

    assertEquals(105, yawDegrees(m_mount.robotToCameraAt(Seconds.of(10.01))), 1e-3);
    assertEquals(120, yawDegrees(m_mount.robotToCameraAt(Seconds.of(10.05))), 1e-3);
  }

  @Test
  void theTurretIsWhereItIsBeforeAnythingIsRemembered() {
    assertEquals(90, yawDegrees(m_mount.robotToCameraAt(Seconds.of(10))), kEpsilon);
  }

  @Test
  void itIsOnlyListenedToWithTheTurretTurnedItsWay() {
    // From 75 to 185 degrees. The second of those is past where a heading wraps round.
    turnTo(74, 10.0);
    assertFalse(m_mount.isUsableAt(Seconds.of(10.0)));
    turnTo(76, 11.0);
    assertTrue(m_mount.isUsableAt(Seconds.of(11.0)));
    turnTo(184, 12.0);
    assertTrue(m_mount.isUsableAt(Seconds.of(12.0)));
    turnTo(186, 12.5);
    assertFalse(m_mount.isUsableAt(Seconds.of(12.5)));
    assertTrue(m_mount.isUsableAt(Seconds.of(12.1)), "it was then, though");
  }
}
