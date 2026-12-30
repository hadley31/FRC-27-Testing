package first.robot.command;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Seconds;

import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.tunable.Tunable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Time;

import first.lib.tuning.TrackedTunables;
import first.lib.util.GeometryUtil;
import first.robot.RobotState;
import first.robot.mechanism.MechanismConstants;
import first.robot.mechanism.drive.Drive;
import first.robot.mechanism.feeder.Feeder;
import first.robot.mechanism.flywheel.Flywheel;
import first.robot.mechanism.hood.Hood;
import first.robot.mechanism.indexer.Indexer;
import first.robot.mechanism.intake.IntakePivot;
import first.robot.mechanism.intake.IntakeRollers;
import first.robot.mechanism.turret.Turret;
import first.robot.util.FieldConstants;
import first.robot.util.ShotCalculationUtil;
import first.robot.util.ShotParameters;
import first.robot.util.ShotProfile;
import first.robot.util.SwerveInputStream;
import first.robot.util.Tuning;
import first.robot.util.TurretSnapshot;

/**
 * Every command the opmodes are built from, in one place.
 *
 * <p>Commands here read the robot from {@link RobotState}, and change it only through the mechanisms
 * passed in.
 */
public class RobotCommandFactory {
  /**
   * Where the turret parks while the chassis does the aiming, in fixed-turret mode: pointing left, as it
   * is when the robot is switched on.
   *
   * <p>Any value works -- {@link ShotCalculationUtil#chassisHeadingForTurretBore} subtracts it -- so this
   * can move without touching the arithmetic.
   *
   * <p>It has to be inside the turret's travel, and it is only as good as the turret's zero: if zero
   * is not straight ahead, the chassis aims off by exactly the difference, with nothing pointing at
   * the cause.
   */
  private static final Angle kFixedTurretAngle = MechanismConstants.kTurretHomeAngle;

  /** How close the chassis heading must be, in fixed-turret mode, before fuel is fed. */
  private static final Angle kChassisAimTolerance = Degrees.of(2.0);

  /** How fast the rollers pull fuel in. */
  private static final Tunable<AngularVelocity> kIntakeRollerSpeed = TrackedTunables
      .addPersistentMeasure("IntakeRollers/RollerSpeed", MechanismConstants.kIntakeRollersInSpeed);

  private static final Angle kIntakeStowedAngle = Degrees.of(40);

  /** Folded right up, which there is only room for with the turret and hood out of the way. */
  private static final Angle kIntakeTuckedAngle = Degrees.of(65);

  // Shaking the intake between these keeps fuel moving towards the shooter.
  private static final Angle kIntakeShakeUpperAngle = Degrees.of(45);
  private static final Angle kIntakeShakeLowerAngle = Degrees.of(20);
  private static final Time kIntakeShakeTime = Seconds.of(0.2);

  // One press of a trim button.
  private static final double kFlywheelTrimStep = 0.05;
  private static final double kTimeOfFlightTrimStep = 0.05;
  private static final Angle kHoodTrimStep = Degrees.of(0.5);
  private static final Angle kTurretTrimStep = Degrees.of(1);

  /**
   * How slowly the chassis must be turning before its aim is believed.
   *
   * <p>A heading within tolerance in passing is not an aim. It matters more than usual here because
   * the shot solution leads for the turret pivot's velocity, and the pivot rides a lever arm: while
   * the chassis is swinging hard the lead is large and chasing its own cause, so the setpoint is only
   * trustworthy once the rotation has settled.
   */
  private static final AngularVelocity kChassisAimSettledRate = DegreesPerSecond.of(20);

  private final RobotState m_state;
  private final Drive m_drive;
  private final Turret m_turret;
  private final Hood m_hood;
  private final Flywheel m_flywheel;
  private final Feeder m_feeder;
  private final Indexer m_indexer;
  private final IntakePivot m_intakePivot;
  private final IntakeRollers m_intakeRollers;
  private final ShotCalculationUtil m_shotCalculationUtil = new ShotCalculationUtil(Tuning.kVelocityCompensation);
  private final SwerveInputStream m_driveInputs;

  /** How many of the commands a driver moves fuel with are running. A shot does not feed during one. */
  private int m_fuelOverrides = 0;

  /** What the latest shot feeds with. */
  private Command m_shotFeed = null;

  /**
   * @param state       everything these commands read. The mechanisms after it are the ones they move
   * @param driveInputs the translation the robot's own chassis-aim commands rotate on top of.
   *                    Teleop passes the driver's sticks, so aiming does not freeze them in place;
   *                    auto passes a stream with no sticks behind it, which rotates in place. That
   *                    this is a constructor parameter is why no command in here needs to know which
   *                    mode it is running in.
   */
  public RobotCommandFactory(
      RobotState state,
      Drive drive,
      Turret turret,
      Hood hood,
      Flywheel flywheel,
      Feeder feeder,
      Indexer indexer,
      IntakePivot intakePivot,
      IntakeRollers intakeRollers,
      SwerveInputStream driveInputs) {
    m_state = state;
    m_drive = drive;
    m_turret = turret;
    m_hood = hood;
    m_flywheel = flywheel;
    m_feeder = feeder;
    m_indexer = indexer;
    m_intakePivot = intakePivot;
    m_intakeRollers = intakeRollers;
    m_driveInputs = driveInputs;
  }

  public Command haltAllMechanisms() {
    return Command
        .requiring(m_feeder, m_indexer, m_flywheel, m_turret, m_hood)
        .executing(coroutine -> {
          m_feeder.halt();
          m_indexer.halt();
          m_flywheel.halt();
          m_turret.halt();
          m_hood.halt();
        })
        .named("Halt All Mechanisms");
  }

  public Command stowAllMechanisms() {
    return Command.parallel(
        stowIntake(),
        stowHood())
        .named("Stow All Mechanisms");
  }

  /** Moves fuel into the shooter, whether or not it is ready. */
  public Command feedFuel() {
    return Command.parallel(
        m_indexer.setTargetCommand(MechanismConstants.kIndexerForwardSpeed)
            .whenCanceled(m_indexer::halt)
            .named("Feed Fuel (Indexer)"),
        m_feeder.setTargetCommand(MechanismConstants.kFeederForwardSpeed)
            .whenCanceled(m_feeder::halt)
            .named("Feed Fuel (Feeder)"))
        .named("Feed Fuel");
  }

  /** Moves fuel back out of the shooter. */
  private Command reverseFuel() {
    return Command.parallel(
        m_indexer.setTargetCommand(MechanismConstants.kIndexerReverseSpeed)
            .whenCanceled(m_indexer::halt)
            .named("Reverse Fuel (Indexer)"),
        m_feeder.setTargetCommand(MechanismConstants.kFeederReverseSpeed)
            .whenCanceled(m_feeder::halt)
            .named("Reverse Fuel (Feeder)"))
        .named("Reverse Fuel");
  }

  /** {@link #feedFuel} on a driver's say-so, for when a shot is waiting on something that is wrong. */
  public Command feedFuelRegardless() {
    return overrideShotFeed(feedFuel(), "Feed Fuel Regardless");
  }

  /** Backs fuel out of the shooter, to clear a jam. A shot under way carries on once this ends. */
  public Command unjam() {
    return overrideShotFeed(reverseFuel(), "Unjam");
  }

  /**
   * Has a shot let go of the feeder and indexer before {@code moveFuel} takes them.
   *
   * <p>Simply taking them would cancel everything the shot belongs to, not just its feeding: the
   * scheduler cancels the outermost command that the two do not share. In teleop that is the state
   * machine, and every one of the driver's buttons goes with it.
   */
  private Command overrideShotFeed(Command moveFuel, String name) {
    return Command
        .noRequirements(coroutine -> {
          m_fuelOverrides++;
          var scheduler = coroutine.scheduler();
          coroutine.waitUntil(() -> m_shotFeed == null || !scheduler.isRunning(m_shotFeed));
          coroutine.await(moveFuel);
        })
        .whenCanceled(() -> m_fuelOverrides--)
        .named(name);
  }

  /**
   * Tucks everything in and stops it, for pushing other robots about.
   *
   * <p>The feeder and indexer are left to their default commands, which stop them. Holding on to them
   * would have {@link #unjam} cancel this.
   */
  public Command defend() {
    return Command.parallel(
        m_turret.setTargetCommand(MechanismConstants.kTurretHomeAngle).named("Park Turret"),
        stowHood(),
        m_intakePivot.setTargetCommand(this::tuckedIntakeAngle).named("Tuck Intake"),
        haltIntakeRollers(),
        haltFlywheel())
        .named("Defend");
  }

  /** As far up as the intake can fold without running into the turret or the hood. */
  private Angle tuckedIntakeAngle() {
    boolean inTheWay = m_state.getTurretAngle().gt(Degrees.of(94))
        || m_state.getHoodAngle().gt(Degrees.of(1));

    return inTheWay ? kIntakeStowedAngle : kIntakeTuckedAngle;
  }

  // MARK: - Chassis aiming

  /**
   * Rotates the chassis until its front faces {@code target}, and keeps it facing there.
   *
   * <p>Aims the chassis +X axis at a literal point, which is the right thing for driver aim-assist
   * and for facing a fixed feature. It is <em>not</em> what {@link #autoAim} uses: putting fuel in
   * the hub is a question about where the turret bore points, and the shot solution answers it
   * better than a bearing from the robot's centre can. See {@link #holdChassisHeading}.
   *
   * <p>Runs until canceled, like every other {@code driveCommand}. A heading is held while something
   * else decides it is done -- a shot, or the driver letting go of a button -- rather than finishing
   * on tolerance, which would hand the chassis back at exactly the moment it needs to stay aimed.
   *
   * @param target a field-relative point to face, re-read every cycle: the direction to even a fixed
   *               point changes as the robot drives past it
   */
  public Command pointChassisAtPoint(Supplier<Translation2d> target) {
    return holdChassisHeading(
        () -> {
          var robotPose = m_state.getRobotPose();
          return GeometryUtil.bearing(
              robotPose.getTranslation(), target.get(), robotPose.getRotation());
        },
        "Point Chassis At Point");
  }

  /**
   * Holds a chassis heading that something else recomputes every cycle.
   *
   * <p>The one place a chassis-aim command is built. Everything that aims the chassis differs only in
   * which heading it supplies, so that is the only thing passed in: the controller that turns a
   * heading into a rotation rate belongs to the drive layer, and deciding which heading is worth
   * holding belongs here.
   */
  private Command holdChassisHeading(Supplier<Rotation2d> heading, String name) {
    return m_drive.driveCommand(
        m_driveInputs.getHeadingLockedDriveSupplier(heading), name);
  }

  /**
   * A shot from one known place, as a flywheel speed and a hood angle that do not depend on where the
   * robot thinks it is. For when that is wrong, or for a driver who knows the spot. The turret still aims.
   */
  public record SetpointShot(AngularVelocity flywheelSpeed, Angle hoodAngle) {
    /** Up against the hub. */
    public static final SetpointShot kClose = new SetpointShot(RPM.of(1800), Degrees.of(2));

    /** A pass from the far end of the field. */
    public static final SetpointShot kFullFieldPass = new SetpointShot(RPM.of(2600), Degrees.of(25));

    private ShotParameters aimedLike(ShotParameters solved) {
      return new ShotParameters(solved.targetTurretAngle(), hoodAngle, flywheelSpeed);
    }
  }

  public Command autoAim() {
    return autoAim(new ChassisAimGoal(), Optional.empty());
  }

  public Command prepareSetpointShot(SetpointShot shot) {
    return autoAim(new ChassisAimGoal(), Optional.of(shot));
  }

  /**
   * Aims everything that can be aimed at the hub, or at where passes go, including the chassis when
   * {@link Tuning#kFixedTurretMode} says the chassis is what aims.
   *
   * <p>One solution per cycle feeds every consumer. The turret and hood take it directly; the
   * chassis takes it through {@link ShotCalculationUtil#chassisHeadingForTurretBore}, which is the
   * same solve read differently rather than a second one -- two solves would take their snapshots at
   * different instants, aim at marginally different virtual targets, and overwrite each other's
   * {@code ShotCalculation/*} log keys within one loop.
   *
   * @param goal where the chassis heading is published for the forked child and the feed gate
   * @param setpoint used in place of the flywheel speed and hood angle that were solved for. The driver
   *     aims the chassis for one of these, since they are for when the robot cannot
   */
  private Command autoAim(ChassisAimGoal goal, Optional<SetpointShot> setpoint) {
    return Command
        .requiring(m_flywheel, m_turret, m_hood)
        .executing(coroutine -> {
          Command chassisAim = holdChassisHeading(goal::heading, "Point Chassis At Hub");
          boolean aiming = false;

          while (true) {
            boolean fixedTurret = Tuning.kFixedTurretMode.get();
            boolean chassisAims = fixedTurret && setpoint.isEmpty();

            // Taken once and reused, so the turret setpoint and the chassis heading describe the
            // same instant.
            TurretSnapshot snapshot = currentTurretSnapshot();
            ShotParameters solved = calculateShot(snapshot);
            ShotParameters parameters = setpoint.map(shot -> shot.aimedLike(solved)).orElse(solved);

            m_flywheel.setTarget(parameters.targetFlywheelSpeed());
            m_hood.setTarget(parameters.targetHoodAngle());
            m_turret.setTarget(turretTarget(parameters));

            goal.set(
                ShotCalculationUtil.chassisHeadingForTurretBore(
                    snapshot, parameters, kFixedTurretAngle),
                chassisAims);

            Logger.recordOutput("AutoAim/FixedTurretMode", fixedTurret);
            Logger.recordOutput("AutoAim/DesiredChassisHeading", goal.heading());

            // Edge-triggered rather than polling whether the child is running. "Not running" also
            // means "something else took the drivetrain", so a level-triggered version would re-fork
            // and steal it back every cycle -- and at equal priority it would win, fighting a path
            // follower for the chassis indefinitely. Losing it once and staying lost is the right
            // answer: whoever took it wanted it.
            if (chassisAims && !aiming) {
              coroutine.fork(chassisAim);
              aiming = true;
            } else if (!chassisAims && aiming) {
              coroutine.scheduler().cancel(chassisAim);
              aiming = false;
            }

            coroutine.yield();
          }
        })
        .named("Auto Aim");
  }

  public Command autoAimAndShoot() {
    return autoAimAndShoot(Optional.empty());
  }

  public Command shootSetpointShot(SetpointShot shot) {
    return autoAimAndShoot(Optional.of(shot));
  }

  private Command autoAimAndShoot(Optional<SetpointShot> setpoint) {
    var goal = new ChassisAimGoal();

    return Command.noRequirements(coroutine -> {
      // Forked rather than bound to a trigger. A binding made in here would schedule the feed
      // against the scheduler's own event loop, which is polled outside command execution, so the
      // feed would go on the queue with this command recorded as its parent. If this command loses
      // the chassis in the window between being queued and being promoted -- which is a single
      // mechanism conflict away -- the feed is promoted with a parent that is already gone, and
      // nothing in the scheduler is looking for it. Forking starts it as a child of this command
      // directly, so it is cancelled along with this command instead of outliving it.
      coroutine.fork(feedWhileAimed(goal));

      coroutine.await(autoAim(goal, setpoint));
    }).named("Auto Shoot");
  }

  /**
   * Feeds fuel for as long as the shot is on, and stops the moment it is not or a driver takes over.
   *
   * <p>The chassis term is what keeps fixed-turret mode from feeding mid-swing: the turret reports
   * "on target" the instant it reaches its parked angle, which says nothing at all about where the
   * robot is pointed.
   *
   * @param goal the aim the shot is being taken against
   * @return the command, meant to be forked by {@link #autoAimAndShoot} rather than scheduled on its own.
   */
  private Command feedWhileAimed(ChassisAimGoal goal) {
    BooleanSupplier onTarget = () -> m_fuelOverrides == 0
        && m_state.isReadyToKeepFiring()
        && goal.isAimed(
            m_state.getRobotPose().getRotation(),
            // Robot-relative, since a rotation rate is the same number in either frame and the
            // field-relative accessor would rotate two translations to arrive at it.
            DegreesPerSecond.of(Math.toDegrees(m_state.getRobotRelativeSpeeds().omega)),
            kChassisAimTolerance,
            kChassisAimSettledRate);

    Command feed = feedFuel().until(() -> !onTarget.getAsBoolean()).named("Feed While Aimed");

    return Command.noRequirements(coroutine -> {
      m_shotFeed = feed;

      while (true) {
        // Starting asks for more than carrying on does. Readiness holds through a brief dip, so for a
        // moment after the aim moves it still speaks for the old one.
        coroutine.waitUntil(() -> onTarget.getAsBoolean() && m_state.isReadyToFire());
        coroutine.await(feed);
      }
    }).named("Feed When Aimed");
  }

  // MARK: - Turret

  /**
   * The turret's default command: aims at the hub while {@link Tuning#kAutoAim} is set, and holds
   * whatever it was last told when it is not. In {@link Tuning#kFixedTurretMode} aiming the turret
   * means parking it, since the chassis is what will turn.
   *
   * <p>One long-running command that reads the toggle each cycle, rather than a command gated by the
   * toggle. A default command's binding is scheduled continuously while its mechanism is free, so a
   * command that ended when the toggle went false would be re-scheduled and end again every single
   * loop. Branching inside the body is what makes the toggle flippable at no cost.
   *
   * <p>Priority sits below {@link Command#DEFAULT_PRIORITY} so that anything else wanting the turret
   * -- {@link #autoAim}, a tuning routine -- simply takes it, and gets it back on its own when that
   * command ends. It also requires nothing but the turret, which a default command may not do
   * anyway: that is why this tracks only the turret and leaves the hood and flywheel to
   * {@code autoAim}.
   */
  public Command trackHubWithTurret() {
    return m_turret.run(coroutine -> {
      while (true) {
        if (Tuning.kAutoAim.get()) {
          m_turret.setTarget(turretTarget(calculateShot(currentTurretSnapshot())));
        }

        coroutine.yield();
      }
    })
        .withPriority(Command.DEFAULT_PRIORITY - 1)
        .named("Track Hub With Turret");
  }

  /** Where the turret belongs for a shot: on target, unless the chassis is doing the aiming. */
  private Angle turretTarget(ShotParameters parameters) {
    return Tuning.kFixedTurretMode.get()
        ? kFixedTurretAngle
        : parameters.targetTurretAngle();
  }

  // MARK: - Feeder

  public Command haltFeeder() {
    return m_feeder.haltCommand();
  }

  public Command haltIndexer() {
    return m_indexer.haltCommand();
  }

  // MARK: - Flywheel

  public Command haltFlywheel() {
    return m_flywheel.haltCommand();
  }

  // MARK: - Hood

  public Command stowHood() {
    return m_hood.setTargetCommand(Degrees.zero()).named("Stow Hood");
  }

  // MARK: - Intake

  public Command extendIntakePivot() {
    return m_intakePivot.setTargetCommand(Degrees.zero()).named("Extend Intake Pivot");
  }

  public Command stowIntakePivot() {
    return m_intakePivot.setTargetCommand(kIntakeStowedAngle).named("Stow Intake Pivot");
  }

  public Command haltIntakeRollers() {
    return m_intakeRollers.haltCommand();
  }

  public Command runIntakeRollersIn() {
    return m_intakeRollers.setTargetCommand(kIntakeRollerSpeed).named("Run Intake Rollers In");
  }

  public Command runIntakeRollersOut() {
    return m_intakeRollers.setTargetCommand(() -> kIntakeRollerSpeed.get().unaryMinus())
        .named("Run Intake Rollers Out");
  }

  /** Turns the rollers gently inwards, so that fuel does not fall back out. */
  public Command holdFuelWithRollers() {
    return m_intakeRollers.setTargetCommand(MechanismConstants.kIntakeRollersStowedSpeed)
        .named("Hold Fuel With Rollers");
  }

  public Command intakeFuel() {
    // A parallel group, not a fork-and-return: a body that forks and falls off the end completes on
    // the cycle it starts, which cancels the children with it and -- when this is a state machine
    // state -- exits the whole machine before any transition out of it is ever polled.
    return Command.parallel(
        extendIntakePivot(),
        runIntakeRollersIn())
        .named("Intake Fuel");
  }

  public Command stowIntake() {
    return Command.parallel(
        stowIntakePivot(),
        holdFuelWithRollers())
        .named("Stow Intake");
  }

  /** Shakes fuel loose and towards the shooter. For while the robot is shooting. */
  public Command shakeIntake() {
    return Command.parallel(
        m_intakePivot.run(coroutine -> {
          while (true) {
            m_intakePivot.setTarget(kIntakeShakeUpperAngle);
            coroutine.wait(kIntakeShakeTime);
            m_intakePivot.setTarget(kIntakeShakeLowerAngle);
            coroutine.wait(kIntakeShakeTime);
          }
        }).named("Shake Intake Pivot"),
        holdFuelWithRollers())
        .named("Shake Intake");
  }

  // MARK: - Trim

  // These step the corrections in Tuning.shotTrim(), by a number of button presses, negative for down.

  public Command trimFlywheel(int presses) {
    return trim("Trim Flywheel", () -> Tuning.kFlywheelTrim.set(
        Tuning.kFlywheelTrim.get() + presses * kFlywheelTrimStep));
  }

  public Command trimTimeOfFlight(int presses) {
    return trim("Trim Time Of Flight", () -> Tuning.kTimeOfFlightTrim.set(
        Tuning.kTimeOfFlightTrim.get() + presses * kTimeOfFlightTrimStep));
  }

  public Command trimHood(int presses) {
    return trim("Trim Hood", () -> Tuning.kHoodTrim.set(
        Tuning.kHoodTrim.get().plus(kHoodTrimStep.times(presses))));
  }

  /** Positive presses aim further left. */
  public Command trimTurret(int presses) {
    return trim("Trim Turret", () -> Tuning.kTurretTrim.set(
        Tuning.kTurretTrim.get().plus(kTurretTrimStep.times(presses))));
  }

  private static Command trim(String name, Runnable step) {
    return Command.noRequirements(coroutine -> step.run()).named(name);
  }

  // MARK: - Solving

  /**
   * @param turret the instant to solve for. Taken by the caller rather than fetched here, so that a
   *               caller consuming the solution more than once -- the turret and the chassis both
   *               aiming from it -- gets one instant rather than two.
   */
  private ShotParameters calculateShot(TurretSnapshot turret) {
    Translation3d target = m_state.isPassing()
        ? FieldConstants.getPassTarget(m_state.getRobotPose().getY())
        : FieldConstants.getHubPosition3d();

    return m_shotCalculationUtil.calculateShot(
        turret, target, currentShotProfile(), Tuning.shotTrim());
  }

  /** The snapshot a shot should be solved from now, projected forward by the actuation latency. */
  private TurretSnapshot currentTurretSnapshot() {
    return m_state.getTurretSnapshot(currentShotProfile().actuationLatency());
  }

  /**
   * The tables for the kind of shot the robot is in the right place for.
   *
   * <p>Fetched fresh every solution rather than held in a field, since that changes as the robot drives.
   */
  private ShotProfile currentShotProfile() {
    return m_state.isPassing()
        ? Tuning.kPassingShotProfile.profile()
        : Tuning.kScoringShotProfile.profile();
  }
}
