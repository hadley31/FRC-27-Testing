package first.robot.util;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.List;

import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.CANBus;

import first.lib.util.GeometryUtil;
import first.robot.mechanism.drive.TunerConstants;
import first.robot.mechanism.vision.apriltag.AprilTagCameraConfig;

public class Constants {

  public static final double kControllerDeadband = 0.1;

  public static final class RobotModeConstants {
    /** How the robot code is being run, which selects the AdvantageKit logging configuration. */
    public enum Mode {
      /** Running on a real robot. */
      REAL,
      /** Running a physics simulator. */
      SIM,
      /** Replaying a log file from a real robot. */
      REPLAY
    }

    /** Which mode to use when not running on a real robot. Set to REPLAY to replay a log. */
    public static final Mode kSimMode = Mode.SIM;

    public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : kSimMode;
  }

  public static final class DriveConstants {
    public static final LinearVelocity kMaxLinearVelocity = MetersPerSecond.of(4.5);

    /** Nine tenths of how fast the robot turns with its wheels, all equally far out, at full speed. */
    public static final AngularVelocity kMaxAngularVelocity = RadiansPerSecond.of(
        0.9 * kMaxLinearVelocity.in(MetersPerSecond)
            / Math.hypot(TunerConstants.kFrontLeft.LocationX, TunerConstants.kFrontLeft.LocationY));
  }

  public static final class ElectricalConstants {
    /** The swerve modules and the gyro, which have to share one bus to be sampled together. */
    public static final CANBus DRIVE_BUS = new CANBus("drive");

    /** Everything else. */
    public static final CANBus MECHANISM_BUS = new CANBus("mechs");

    /** How far the battery may sag before the outputs are cut, which is further than by default. */
    public static final Voltage BROWNOUT_VOLTAGE = Volts.of(6.5);

    /** Where the outputs come back. The 2026 robot's controller had this built in. */
    public static final Voltage BROWNOUT_RECOVERY_VOLTAGE = Volts.of(7.5);
  }

  public static final class RobotGeometryConstants {
    public static final Translation3d kRobotToTurret3d = new Translation3d(Inches.of(-3.75), Inches.of(7.25),
        Inches.of(13.25));
    public static final Translation2d kRobotToTurret = kRobotToTurret3d.toTranslation2d();

    public static final Transform3d kTurretToCamera = new Transform3d(Inches.of(6.359), Inches.of(0), Inches.of(1.792),
        GeometryUtil.rotation3dFromPitch(Degrees.of(-24)));

    // Where each AprilTag camera sits relative to the robot origin. Bolted to the chassis rather
    // than riding the turret, so unlike the turret camera above these are true at every turret
    // angle and need no per-loop correction. All three are pitched up slightly, to put the tags
    // nearer the middle of the frame than the floor is.
    public static final Transform3d kRobotToRearCamera = new Transform3d(
        new Translation3d(Inches.of(-9.394), Inches.of(-12.564), Inches.of(20.659)),
        new Rotation3d(Degrees.zero(), Degrees.of(-14), Degrees.of(160)));

    public static final Transform3d kRobotToRightCamera = new Transform3d(
        new Translation3d(Inches.of(-5.587), Inches.of(-13.648), Inches.of(20.6695)),
        new Rotation3d(Degrees.zero(), Degrees.of(-14), Degrees.of(-60)));

    public static final Transform3d kRobotToLeftCamera = new Transform3d(
        new Translation3d(Inches.of(1.054), Inches.of(14.429), Inches.of(10.172)),
        new Rotation3d(Degrees.zero(), Degrees.of(-12), Degrees.of(70)));

    public static final Distance kRobotWidthWithBumpers = Inches.of(38.438);
    public static final Distance kRobotLengthWithBumpers = Inches.of(31.256);
  }

  public static final class VisionConstants {
    /**
     * Every AprilTag camera on the chassis, declared once. {@code Robot} adds the one on the turret, as
     * where that is depends on the turret.
     *
     * <p>Nothing here says how a camera is read: {@code AprilTagVisionFactory} turns each of these
     * into a real camera, a simulated one or a replay placeholder depending on the mode. Adding a
     * camera to the robot means adding a line here and nothing else.
     */
    public static final List<AprilTagCameraConfig> kCameras = List.of(
        new AprilTagCameraConfig("Rear", RobotGeometryConstants.kRobotToRearCamera),
        new AprilTagCameraConfig("Right", RobotGeometryConstants.kRobotToRightCamera),
        new AprilTagCameraConfig("Left", RobotGeometryConstants.kRobotToLeftCamera));

    public static final String kTurretCameraName = "Turret";

    // The 2026 robot only listened to the turret camera with the turret this far either side of here,
    // and gave it standard deviations of 3 where the others got 2.
    public static final Angle kTurretCameraMiddle = Degrees.of(130);
    public static final Angle kTurretCameraReach = Degrees.of(55);
    public static final double kTurretCameraStdDevScale = 1.5;
  }
}
