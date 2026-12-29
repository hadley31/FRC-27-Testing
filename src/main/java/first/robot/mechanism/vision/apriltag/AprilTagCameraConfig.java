package first.robot.mechanism.vision.apriltag;

import org.wpilib.math.geometry.Transform3d;

/**
 * One AprilTag camera as declared, with nothing in it about how the camera is read.
 *
 * <p>These values are everything that distinguishes one camera from another and that is true in
 * every robot mode: the real camera, its simulated stand-in and its replay placeholder all describe
 * the same camera in the same place. Separating them from the IO is what lets the cameras be
 * declared once, as data, and lets an {@link AprilTagVisionFactory} decide per mode what to build
 * from each declaration.
 *
 * @param name          the camera's name, which must match the name the coprocessor publishes under
 *                      and the name its inputs were logged under, since that is what selects the
 *                      recorded inputs during replay
 * @param mount         where the camera sits on the robot
 * @param stdDevScale   how many times less this camera is to be trusted than its solves alone say. 1
 *                      for a camera whose place on the robot is as well known as any other's
 */
public record AprilTagCameraConfig(String name, AprilTagCameraMount mount, double stdDevScale) {
  /** A camera bolted to the chassis, at {@code robotToCamera} from the robot origin. */
  public AprilTagCameraConfig(String name, Transform3d robotToCamera) {
    this(name, new AprilTagCameraMount.Fixed(robotToCamera), 1.0);
  }
}
