package first.robot.mode;

import java.util.List;
import java.util.Optional;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.opmode.PeriodicOpMode;

import choreo.commands3.AutoFactory;
import first.lib.auto.AutoAction;
import first.lib.auto.AutoPath;
import first.lib.auto.AutoPaths;
import first.lib.auto.AutoPlan;
import first.lib.auto.AutoRunner;
import first.robot.Robot;
import first.robot.command.AutoActions;
import first.robot.command.RobotCommandFactory;
import first.robot.mechanism.drive.DriveHeadingController;
import first.robot.mechanism.drive.DrivePathController;
import first.robot.util.Constants;
import first.robot.util.SwerveInputStream;

/**
 * What every auto has in common. An auto of its own is a class that extends this one, says what to do in
 * {@link #run}, and has an {@code @Autonomous} annotation so that the driver station lists it:
 *
 * <pre>{@code
 * @Autonomous(name = "Out And Back")
 * public class OutAndBackAutoMode extends AutoMode {
 *   private final AutoPath m_out = path("LeftTrenchFuelBumpShoot");
 *   private final AutoPath m_back = path("LeftBumpShootToLeftStartTrench");
 *
 *   public OutAndBackAutoMode(Robot robot) {
 *     super(robot);
 *   }
 *
 *   @Override
 *   protected void run(Coroutine coroutine) {
 *     placeAtStartOf(coroutine, m_out);
 *     follow(coroutine, m_out);
 *     coroutine.await(m_commands.stowAllMechanisms().withTimeout(Seconds.of(1)));
 *     follow(coroutine, m_back);
 *   }
 * }
 * }</pre>
 *
 * <p>The markers on a path do what {@link AutoActions} says, whichever auto the path is in.
 */
public abstract class AutoMode extends PeriodicOpMode {
  private static final String kTrajectoryLogKey = "RobotState/Odometry/Trajectory/TrajectoryPoses";

  protected final Robot m_robot;
  protected final RobotCommandFactory m_commands;

  private final List<AutoAction> m_actions;
  private final AutoRunner m_runner;
  private final Command m_autoCommand;

  protected AutoMode(Robot robot) {
    m_robot = robot;

    // A stream with no sticks behind it: in auto there is no driver to blend translation with, so a
    // command that aims the chassis rotates in place.
    SwerveInputStream swerveInputStream = SwerveInputStream.of(
        robot.state::getRobotPose,
        new DriveHeadingController(
            Constants.DriveConstants.kMaxAngularVelocity, "SwerveInputStream/Auto"));

    m_commands = new RobotCommandFactory(
        robot.state,
        robot.drive,
        robot.turret,
        robot.hood,
        robot.flywheel,
        robot.feeder,
        robot.indexer,
        robot.intakePivot,
        robot.intakeRollers,
        swerveInputStream);

    // A path commands the drivetrain only while it runs, and the last velocity holds until the next one.
    // Without this the robot drifts while it shoots, and drives on once it has run out of paths.
    robot.drive.setDefaultCommand(
        robot.drive.driveCommand(ChassisVelocities::new, "Stand Still"));

    var pathController = new DrivePathController(robot.state::getRobotPose, robot.drive::drive);
    var factory = new AutoFactory(
        robot.state::getRobotPose,
        robot.state::resetPose,
        pathController::followSample,
        true,
        robot.drive,
        (trajectory, isStart) -> {
          boolean isRed = MatchState.getAlliance().equals(Optional.of(Alliance.RED));
          var driven = isRed ? trajectory.flipped() : trajectory;
          Logger.recordOutput(
              kTrajectoryLogKey, Pose2d.struct, isStart ? driven.getPoses() : new Pose2d[0]);
        });

    m_actions = AutoActions.all(m_commands);
    m_runner = new AutoRunner(factory, m_actions);
    m_autoCommand = Command.noRequirements(this::run)
        .withPriority(AutoRunner.kAutoPriority)
        .named("Auto");
  }

  /**
   * The auto, start to finish. When this comes back, the robot stands still until the auto period is over.
   */
  protected abstract void run(Coroutine coroutine);

  /**
   * A path from Choreo. Ask for it in a field, and a name that does not exist raises an alert when the
   * opmode is selected instead of when the match starts.
   */
  protected static AutoPath path(String name) {
    return AutoPaths.load(name);
  }

  /** Takes the robot to be at the start of a path. Do this before anything that depends on where it is. */
  protected final void placeAtStartOf(Coroutine coroutine, AutoPath path) {
    m_runner.placeAtStartOf(coroutine, path);
  }

  /** Drives a path and does what its markers say. Comes back once all of that is finished. */
  protected final void follow(Coroutine coroutine, AutoPath path) {
    m_runner.follow(coroutine, path, Optional.empty());
  }

  /** Does a whole plan. */
  protected final void run(Coroutine coroutine, AutoPlan plan) {
    m_runner.run(coroutine, plan);
  }

  /** What the markers on a path can ask for. */
  protected final List<AutoAction> actions() {
    return m_actions;
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(m_autoCommand);
  }

  @Override
  public final void periodic() {
    m_runner.poll();
  }

  /**
   * Stops the auto.
   *
   * <p>By hand, because the scheduler goes by the id of the opmode, and the next instance of this one has
   * the same id.
   */
  @Override
  public void end() {
    Scheduler.getDefault().cancel(m_autoCommand);
    m_runner.stop();
  }
}
