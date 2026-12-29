package first.robot.mechanism.vision.apriltag;

import org.wpilib.math.geometry.Transform3d;
import org.wpilib.units.measure.Time;

/**
 * Where a camera is on the robot, which depends on when for one that rides on a mechanism.
 *
 * <p>Always asked about the moment a frame was captured. By the time a frame is read it is tens of
 * milliseconds old, and a turret can turn several degrees in that time.
 */
@FunctionalInterface
public interface AprilTagCameraMount {
  /** Where the camera sat relative to the robot origin at {@code timestamp}. */
  Transform3d robotToCameraAt(Time timestamp);

  /** Whether what the camera saw at {@code timestamp} is worth having. */
  default boolean isUsableAt(Time timestamp) {
    return true;
  }

  /** A camera bolted to the chassis. */
  record Fixed(Transform3d robotToCamera) implements AprilTagCameraMount {
    @Override
    public Transform3d robotToCameraAt(Time timestamp) {
      return robotToCamera;
    }
  }
}
