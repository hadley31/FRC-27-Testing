package first.robot.mechanism.turret;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Seconds;

import java.util.function.Supplier;

import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Time;

import first.lib.util.GeometryUtil;
import first.robot.mechanism.vision.apriltag.AprilTagCameraMount;
import first.robot.util.Constants.RobotGeometryConstants;
import first.robot.util.Constants.VisionConstants;

/** The camera on the turret, placed by where the turret was when the camera took each frame. */
public class TurretCameraMount implements AprilTagCameraMount {
  private static final Time kHistory = Seconds.of(1);

  private final Supplier<Angle> m_turretAngle;
  private final TimeInterpolatableBuffer<Double> m_turretDegrees = TimeInterpolatableBuffer
      .createDoubleBuffer(kHistory.in(Seconds));

  public TurretCameraMount(Supplier<Angle> turretAngle) {
    m_turretAngle = turretAngle;
  }

  /** Remembers where the turret is now. Call every loop, once the turret has been read. */
  public void update() {
    m_turretDegrees.addSample(
        RobotController.getMeasureTime().in(Seconds), m_turretAngle.get().in(Degrees));
  }

  /** Where the camera is relative to the robot origin with the turret at {@code turretAngle}. */
  public static Transform3d robotToCamera(Angle turretAngle) {
    return new Transform3d(
        RobotGeometryConstants.kRobotToTurret3d, GeometryUtil.rotation3dFromYaw(turretAngle))
        .plus(RobotGeometryConstants.kTurretToCamera);
  }

  @Override
  public Transform3d robotToCameraAt(Time timestamp) {
    return robotToCamera(turretAngleAt(timestamp));
  }

  @Override
  public boolean isUsableAt(Time timestamp) {
    return turretAngleAt(timestamp).isNear(
        VisionConstants.kTurretCameraMiddle, VisionConstants.kTurretCameraReach);
  }

  private Angle turretAngleAt(Time timestamp) {
    return m_turretDegrees.getSample(timestamp.in(Seconds))
        .map(Degrees::of)
        .orElseGet(m_turretAngle);
  }
}
