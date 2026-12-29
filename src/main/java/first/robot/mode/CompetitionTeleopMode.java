package first.robot.mode;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

import first.lib.command3.ButtonTransitions;
import first.robot.Robot;
import first.robot.command.RobotCommandFactory;
import first.robot.command.RobotCommandFactory.SetpointShot;
import first.robot.mechanism.drive.DriveHeadingController;
import first.robot.oi.CompetitionDriverControls;
import first.robot.oi.TrimControls;
import first.robot.util.Constants;
import first.robot.util.SwerveInputStream;
import first.robot.util.Tuning;

/**
 * The teleoperated driver experience: controller bindings, the drive default command, and the state
 * machine that moves the robot between superstructure modes.
 *
 * <p>Constructed by the framework when the driver station selects this opmode, which is also when
 * the default commands below are registered: everything an opmode wires up is scoped to that
 * opmode, so the scheduler drops it on its own once another opmode is selected.
 *
 * <p>The one thing that scope does not cover is a re-run. The framework closes an opmode when the
 * robot disables and immediately builds a fresh instance under the <i>same</i> opmode id, so a
 * binding made from this constructor is still live when the next instance makes its own. Default
 * commands survive that -- the newest binding for a mechanism wins and the scheduler cancels the
 * rest -- but a second {@code onTrue} on the same button would fire twice, which for a toggle means
 * not at all. So the button bindings are made from inside {@link #m_teleopCommand} instead, where
 * they are scoped to that command's run and dropped with it.
 */
@Teleop(name = "Competition Teleop")
public class CompetitionTeleopMode extends PeriodicOpMode {
  /** How fast the robot drives while it shoots at the hub, as a part of its full speed. */
  private static final double kShootingDriveScale = 0.25;

  /** How quickly the sticks may move while it does, in full travels per second. */
  private static final double kShootingStickRate = 1.0;

  private final Robot m_robot;
  private final CompetitionDriverControls m_driverControls;
  private final TrimControls m_trimControls;
  private final RobotCommandFactory m_robotCommands;
  private final StateMachine m_stateMachine;
  private final Command m_teleopCommand;
  private boolean m_isShooting = false;

  public CompetitionTeleopMode(Robot robot) {
    m_robot = robot;
    m_driverControls = new CompetitionDriverControls(0);
    m_trimControls = new TrimControls(1);

    SwerveInputStream swerveInputStream = SwerveInputStream.of(
        robot.state::getRobotPose,
        new DriveHeadingController(
            Constants.DriveConstants.kMaxAngularVelocity, "SwerveInputStream/Teleop"),
        steadyWhileShooting(m_driverControls::getDriveForward),
        steadyWhileShooting(m_driverControls::getDriveLeft),
        () -> m_driverControls.getDriveRotate() * (isShootingAtHub() ? kShootingDriveScale : 1.0));

    // Built from the driver's stream, so a command that aims the chassis for the robot still leaves
    // translation under the driver's hand rather than freezing them in place while it turns.
    m_robotCommands = new RobotCommandFactory(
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

    Command joystickDriveCommand = robot.drive.driveCommand(
        swerveInputStream.getNormalDriveSupplier(), "Joystick Drive");

    robot.drive.setDefaultCommand(joystickDriveCommand);
    robot.intakePivot.setDefaultCommand(m_robotCommands.stowIntakePivot());
    robot.intakeRollers.setDefaultCommand(m_robotCommands.haltIntakeRollers());
    robot.feeder.setDefaultCommand(m_robotCommands.haltFeeder());
    robot.indexer.setDefaultCommand(m_robotCommands.haltIndexer());
    robot.turret.setDefaultCommand(m_robotCommands.trackHubWithTurret());
    robot.hood.setDefaultCommand(m_robotCommands.stowHood());
    robot.flywheel.setDefaultCommand(m_robotCommands.haltFlywheel());

    m_stateMachine = buildStateMachine();
    m_teleopCommand = buildTeleopCommand();
  }

  /** Binds the driver's buttons and starts the state machine for the length of the enabled run. */
  @Override
  public void start() {
    Scheduler.getDefault().schedule(m_teleopCommand);
  }

  /**
   * Stops driving the robot.
   *
   * <p>The command outlives the opmode's scope -- the next instance is created under the same
   * opmode id -- so it has to be cancelled by hand rather than left to the scheduler.
   */
  @Override
  public void end() {
    Scheduler.getDefault().cancel(m_teleopCommand);
  }

  private Command buildTeleopCommand() {
    return Command.noRequirements(coroutine -> {
      // Bound from inside the command, so the binding is scoped to this run of teleop rather than
      // to the opmode, and is gone by the time the next instance binds the same button.
      //
      // A toggle rather than a hold: switching which joint aims is a decision about the rest of the
      // match, not something to keep a thumb on. Auto-aim reads it every cycle, so it takes effect
      // whether or not the robot is currently shooting.
      m_driverControls.toggleFixedTurretMode().onTrue(toggleFixedTurretMode());
      m_driverControls.resetHeading().onTrue(resetHeading());

      // Alongside whatever mode the robot is in, rather than modes of their own.
      m_driverControls.unjam().whileTrue(m_robotCommands.unjam());
      m_driverControls.feedRegardless().whileTrue(m_robotCommands.feedFuelRegardless());

      m_driverControls.increaseFlywheelSpeed().onTrue(m_robotCommands.trimFlywheel(1));
      m_driverControls.decreaseFlywheelSpeed().onTrue(m_robotCommands.trimFlywheel(-1));
      m_driverControls.aimFurtherLeft().onTrue(m_robotCommands.trimTurret(1));
      m_driverControls.aimFurtherRight().onTrue(m_robotCommands.trimTurret(-1));

      m_trimControls.increaseFlywheelSpeed().onTrue(m_robotCommands.trimFlywheel(1));
      m_trimControls.decreaseFlywheelSpeed().onTrue(m_robotCommands.trimFlywheel(-1));
      m_trimControls.increaseHoodAngle().onTrue(m_robotCommands.trimHood(1));
      m_trimControls.decreaseHoodAngle().onTrue(m_robotCommands.trimHood(-1));
      m_trimControls.increaseTimeOfFlight().onTrue(m_robotCommands.trimTimeOfFlight(1));
      m_trimControls.decreaseTimeOfFlight().onTrue(m_robotCommands.trimTimeOfFlight(-1));

      coroutine.await(m_stateMachine);
    }).named("Competition Teleop");
  }

  private Command toggleFixedTurretMode() {
    return Command.noRequirements(
        coroutine -> Tuning.kFixedTurretMode.set(!Tuning.kFixedTurretMode.get()))
        .named("Toggle Fixed Turret Mode");
  }

  private Command resetHeading() {
    return Command.noRequirements(coroutine -> m_robot.state.resetHeading())
        .named("Reset Heading");
  }

  /** A shot at the hub is thrown off by the robot changing speed under it. A pass can stand it. */
  private boolean isShootingAtHub() {
    return m_isShooting && !m_robot.state.isPassing();
  }

  /** One of the translation sticks, slowed down and kept from jumping about while the robot shoots. */
  private DoubleSupplier steadyWhileShooting(DoubleSupplier stick) {
    var limiter = new SlewRateLimiter(kShootingStickRate);

    return () -> {
      double value = stick.getAsDouble();
      // Kept up to date all the time, so that it knows where the stick has been when a shot starts.
      double limited = limiter.calculate(value);

      // Letting go still stops the robot at once.
      return isShootingAtHub() && value != 0 ? limited * kShootingDriveScale : value;
    };
  }

  /**
   * The modes the robot can be in, each with the button that leads to it from every other one.
   *
   * <p>A shot takes two modes and two presses of its button: the first aims and gets the flywheel up to
   * speed, and the second lets the fuel go once everything is ready.
   */
  private StateMachine buildStateMachine() {
    var stateMachine = new StateMachine("Driver Controls State Machine");
    var buttons = new LinkedHashMap<State, BooleanSupplier>();

    /*
     * DEFINE STATES
     */
    // First, because its two buttons are also the ones for stowing and for the close shot.
    buttons.put(
        stateMachine.addState(m_robotCommands.defend()), m_driverControls.setModeToDefend());

    var stowState = stateMachine.addState(m_robotCommands.stowAllMechanisms());
    buttons.put(stowState, m_driverControls.setModeToStow());
    buttons.put(
        stateMachine.addState(m_robotCommands.intakeFuel()), m_driverControls.setModeToIntake());

    var shots = new LinkedHashMap<State, State>();
    addShot(stateMachine, shots, buttons, m_driverControls.setModeToScore(),
        Command.parallel(m_robotCommands.autoAim(), m_robotCommands.shakeIntake())
            .named("Prepare To Score"),
        Command.parallel(m_robotCommands.autoAimAndShoot(), m_robotCommands.shakeIntake())
            .named("Score"));
    addShot(stateMachine, shots, buttons, m_driverControls.setModeToScoreAndIntake(),
        Command.parallel(m_robotCommands.autoAim(), m_robotCommands.intakeFuel())
            .named("Prepare To Score While Intaking"),
        Command.parallel(m_robotCommands.autoAimAndShoot(), m_robotCommands.intakeFuel())
            .named("Score While Intaking"));
    addShot(stateMachine, shots, buttons, m_driverControls.setModeToCloseShot(),
        m_robotCommands.prepareSetpointShot(SetpointShot.kClose),
        m_robotCommands.shootSetpointShot(SetpointShot.kClose));
    addShot(stateMachine, shots, buttons, m_driverControls.setModeToFullFieldPass(),
        m_robotCommands.prepareSetpointShot(SetpointShot.kFullFieldPass),
        m_robotCommands.shootSetpointShot(SetpointShot.kFullFieldPass));

    /*
     * DEFINE TRANSITIONS
     */
    buttons.forEach((to, button) -> {
      buttons.keySet().stream()
          .filter(from -> from != to)
          .forEach(from -> ButtonTransitions.switchOnPress(from, to, button));

      // From a shot being taken as well, but its own button is not a way to stop it.
      shots.forEach((preparing, shooting) -> {
        if (preparing == to) {
          ButtonTransitions.switchOnPress(preparing, shooting, button);
        } else {
          ButtonTransitions.switchOnPress(shooting, to, button);
        }
      });
    });

    /*
     * DEFINE INITIAL STATE
     */
    stateMachine.setInitialState(stowState);

    return stateMachine;
  }

  /**
   * @param shots gets the state that prepares the shot, with the one that takes it
   * @param buttons gets the state that prepares the shot, with its button
   */
  private void addShot(
      StateMachine stateMachine,
      Map<State, State> shots,
      Map<State, BooleanSupplier> buttons,
      BooleanSupplier button,
      Command prepare,
      Command shoot) {
    var preparing = stateMachine.addState(prepare);
    var shooting = stateMachine.addState(shoot);
    shooting.onEnter(() -> m_isShooting = true);
    shooting.onExit(() -> m_isShooting = false);

    shots.put(preparing, shooting);
    buttons.put(preparing, button);
  }
}
