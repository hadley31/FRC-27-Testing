package first.lib.auto;

import java.util.Arrays;
import java.util.List;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import first.lib.auto.AutoPaths.LoadedPath;

/** Paths made up for a test, so that their ends can be made to meet or not on purpose. */
final class TestPaths {
  static final Pose2d kStart = new Pose2d(4.0, -3.0, Rotation2d.ZERO);
  static final Pose2d kShootSpot = new Pose2d(6.0, -1.0, Rotation2d.CCW_90DEG);

  private TestPaths() {
  }

  /** A path that starts and ends at rest. */
  static AutoPath path(String name, Pose2d start, Pose2d end, double seconds, EventMarker... markers) {
    return path(name, start, 0.0, end, 0.0, seconds, markers);
  }

  /**
   * @param startSpeed how fast it starts, along +X, in m/s
   * @param endSpeed   how fast it ends, along +X, in m/s
   */
  static AutoPath path(
      String name, Pose2d start, double startSpeed, Pose2d end, double endSpeed, double seconds,
      EventMarker... markers) {
    return new AutoPath(
        name,
        new Trajectory<>(
            name,
            List.of(sample(0.0, start, startSpeed), sample(seconds, end, endSpeed)),
            List.of(0),
            List.of(markers)),
        true);
  }

  static EventMarker marker(double seconds, String action) {
    return new EventMarker(seconds, action);
  }

  static List<LoadedPath> loaded(AutoPath... paths) {
    return Arrays.stream(paths).map(path -> new LoadedPath(path, 0)).toList();
  }

  private static SwerveSample sample(double t, Pose2d pose, double speed) {
    return new SwerveSample(
        t,
        pose.getX(),
        pose.getY(),
        pose.getRotation().getRadians(),
        speed,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        new double[4],
        new double[4]);
  }
}
