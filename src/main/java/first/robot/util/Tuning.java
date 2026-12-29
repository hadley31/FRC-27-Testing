package first.robot.util;

import static org.wpilib.units.Units.Degrees;

import org.littletonrobotics.junction.Logger;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.units.measure.Angle;

import first.lib.tuning.TrackedTunables;

/**
 * Every feature toggle and tunable table on the robot, and the behaviour each one defaults to in a
 * match.
 *
 * <p>One declaration site is the point: the defaults below are the competition configuration, so
 * they can be reviewed in a single diff, and a robot that has never seen a dashboard plays a valid
 * match. Nothing here should be read from inside a mechanism or an algorithm — see the conventions
 * below.
 *
 * <h2>Where these get read</h2>
 *
 * <ul>
 *   <li><b>Robot-scoped classes</b> that already depend on this robot's configuration — {@code
 *       Robot}, the opmodes, the command factory — may read these directly.
 *   <li><b>Algorithms and filters</b> take the value injected instead, as a {@code BooleanSupplier}
 *       parameter or a field on a value object. {@code PoseEstimator} and {@code ShotCalculationUtil}
 *       work this way, which is what keeps them unit-testable without NetworkTables.
 * </ul>
 *
 * <h2>Toggles versus tuned values</h2>
 *
 * <p>Every {@code addBoolean} below resets to its committed default at every boot — that default
 * <em>is</em> the competition behaviour. A value you actually tune — a gain, a setpoint, an offset
 * — wants one of the {@code addPersistent} methods of {@link TrackedTunables} instead, so it
 * survives the restarts between matches. {@code TrackedTunables.refresh()} then raises a
 * driver-station alert for each persistent value that no longer matches the code. Declare those here
 * too, under their own section.
 *
 * <p>Do not persist a behaviour switch: a persisted kill switch from a
 * Thursday debug session will quietly still be set at Saturday's event.
 *
 * <p>A mechanism's gains and setpoint are already covered — {@code TuningState} claims them under
 * the mechanism's own name, so they need no declaration here.
 *
 * <p>Class initialization publishes the NT topics, so this class must first be touched from the
 * {@code Robot} constructor or later — by then {@code RobotBase} has started the NT server and
 * loaded any saved values. That ordering is load-bearing for a persistent value: touched earlier,
 * it would find nothing saved and publish the code default over it.
 */
public final class Tuning {
  private Tuning() {
  }

  // MARK: - Shot

  /**
   * The shot tables the robot actually shoots with, editable from a dashboard while it runs.
   *
   * <p>Defaults to the table committed in {@link ShotProfile}, so this is the competition
   * configuration until someone edits it, and is that again after a reset. It persists across reboots
   * so a tuning session survives the restarts between matches — watch the published {@code IsDefault}
   * output, and export the result into {@link ShotProfile} rather than leaving it on the robot.
   */
  public static final TunableShotProfile kScoringShotProfile = TunableShotProfile.persistent(
      "ShotProfile/Scoring",
      ShotProfile.kActuationLatency,
      ShotProfile.kScoringTable);

  /** The same for passing, which is what shots are while the robot is away from its alliance zone. */
  public static final TunableShotProfile kPassingShotProfile = TunableShotProfile.persistent(
      "ShotProfile/Passing",
      ShotProfile.kActuationLatency,
      ShotProfile.kPassingTable);

  /**
   * Whether every shot is at the hub, wherever the robot is. For a match where fuel is worth more in the
   * hub from far away than back on the alliance's own side.
   */
  public static final TunableBoolean kForceHubTargeting = TrackedTunables
      .addBoolean("Shot/ForceHubTargeting", false);

  /**
   * Whether shots lead the target to cancel the velocity fuel inherits from a moving turret.
   * Turning this off is the first thing to try when shots drift consistently to one side while
   * moving but land while stationary.
   */
  public static final TunableBoolean kVelocityCompensation = TrackedTunables
      .addBoolean("Shot/VelocityCompensation", true);

  // The four parts of a ShotTrim, which the drivers step up and down during a match. They start again at
  // every boot, so that a correction made for one match is not still there in the next.
  public static final TunableDouble kFlywheelTrim = TrackedTunables.addDouble("ShotTrim/FlywheelScale", 1.0);
  public static final Tunable<Angle> kHoodTrim = TrackedTunables.addMeasure("ShotTrim/HoodOffset", Degrees.zero());
  public static final Tunable<Angle> kTurretTrim = TrackedTunables.addMeasure("ShotTrim/TurretOffset", Degrees.zero());

  /** Starts where the 2026 robot had it, rather than at 1. */
  public static final TunableDouble kTimeOfFlightTrim = TrackedTunables
      .addDouble("ShotTrim/TimeOfFlightScale", 0.9);

  /** The corrections as they stand now. */
  public static ShotTrim shotTrim() {
    return new ShotTrim(
        kFlywheelTrim.get(), kHoodTrim.get(), kTurretTrim.get(), kTimeOfFlightTrim.get());
  }

  // MARK: - Turret

  /**
   * Whether the turret tracks the hub on its own, whenever no command has claimed it.
   *
   * <p>Read inside the turret's default command rather than gating it, so it can be flipped at any
   * time -- see {@code RobotCommandFactory#trackHubWithTurret}. With it off the turret simply holds
   * position when idle. Either way an explicit command, such as auto-aim, takes the turret and the
   * toggle has no say until that command ends.
   */
  public static final TunableBoolean kAutoAim = TrackedTunables.addBoolean("Turret/AutoAim", false);

  /**
   * Whether the turret parks at a fixed angle and the <em>chassis</em> does the aiming instead.
   *
   * <p>The shot solution is unchanged; only which joint executes it differs. The chassis heading is
   * read out of the same solve the turret would have used, by
   * {@code ShotCalculationUtil#chassisHeadingForTurretBore}, so the chassis inherits the turret
   * offset and velocity lead rather than aiming by a cruder rule.
   *
   * <p>Safe to flip mid-match: auto-aim picks the chassis up on the rising edge and gives it back on
   * the falling one. Expect a longer time-to-shot while it is set, since a loaded chassis turns a
   * good deal slower than a turret.
   */
  public static final TunableBoolean kFixedTurretMode = TrackedTunables.addBoolean("Turret/FixedTurretMode",
      false);

  /**
   * Logs the two aiming switches as outputs, which is how the dashboard tells what the robot took them
   * to be from what was asked for. Call once per loop from {@code Robot}.
   */
  public static void logToggles() {
    Logger.recordOutput("RobotState/Toggles/FixedTurretModeEnabled", kFixedTurretMode.get());
    Logger.recordOutput("RobotState/Toggles/AutoAimEnabled", kAutoAim.get());
  }

  // MARK: - Vision

  /**
   * Whether accepted AprilTag observations correct the pose estimate at all.
   *
   * <p>The blunt instrument, and the one to reach for when the estimate is misbehaving and it is not
   * yet clear whether vision is the cause: off, the frames are still gathered, priced and logged, so
   * the log answers the question, while the estimate runs on odometry alone and stops moving in the
   * meantime. Prefer {@link #kSingleTagEstimation} once the log shows the culprit is one-tag frames,
   * since that keeps the multi-tag ones.
   */
  public static final TunableBoolean kEnableVisionObservations = TrackedTunables
      .addBoolean("Vision/EnableVisionObservations", true);

  /**
   * Whether one-tag solves correct the pose estimate at all, or only multi-tag ones do.
   *
   * <p>On by default, because a single tag is still a measurement and the filter prices it as one:
   * most of a match is spent where only one tag is in view, and a robot that ignored those frames
   * would run on odometry alone for most of it. Turn it off when the estimate is visibly being
   * pulled about and the log shows the frames doing the pulling were one-tag ones — a camera with a
   * drifting calibration or a mounting transform measured wrong shows up there first, since a
   * one-tag solve has no second tag to contradict it.
   */
  public static final TunableBoolean kSingleTagEstimation = TrackedTunables
      .addBoolean("Vision/SingleTagEstimation", true);

  // MARK: - Odometry

  /** Whether the pose estimate is clamped to keep the robot footprint inside the field walls. */
  public static final TunableBoolean kWallClamp = TrackedTunables.addBoolean("Odometry/WallClamp", true);

  /** Whether wheel travel is scaled down while the robot is tilted, e.g. crossing a ramp. */
  public static final TunableBoolean kOdometryTiltCompensation = TrackedTunables
      .addBoolean("Odometry/TiltCompensation", false);
}
