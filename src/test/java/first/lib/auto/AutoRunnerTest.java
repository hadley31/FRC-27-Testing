package first.lib.auto;

import static first.lib.auto.TestPaths.kShootSpot;
import static first.lib.auto.TestPaths.kStart;
import static first.lib.auto.TestPaths.marker;
import static first.lib.auto.TestPaths.path;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Timer;

import choreo.commands3.AutoFactory;
import choreo.trajectory.SwerveSample;
import first.robot.FakeRobot;

/** Pins when a marker's action runs, and that no action can take the auto down with it. */
class AutoRunnerTest {
  private static final double kPathSeconds = 0.3;

  private final Scheduler m_scheduler = Scheduler.getDefault();
  private final Mechanism m_drive = new Mechanism() {
  };
  private final Mechanism m_intake = new Mechanism() {
  };

  /** What happened, in order. */
  private final List<String> m_log = new ArrayList<>();
  private final List<Pose2d> m_resets = new ArrayList<>();
  private double m_lastSampleTime = -1.0;

  private AutoRunner m_runner;
  private Command m_auto;

  @BeforeAll
  static void initializeHal() {
    FakeRobot.initializeHal();
  }

  @BeforeEach
  void setUp() {
    setAlliance(AllianceStationID.BLUE_1);
    FakeRobot.setEnabled(true);

    var factory = new AutoFactory(
        Pose2d::new,
        m_resets::add,
        (SwerveSample sample) -> m_lastSampleTime = sample.t,
        true,
        m_drive,
        (trajectory, isStart) -> m_log.add((isStart ? "start " : "end ") + trajectory.name()));

    m_runner = new AutoRunner(factory, List.of(
        AutoAction.started("Intake", () -> logged("Intake", m_intake)),
        AutoAction.started("Stow", () -> logged("Stow", m_intake)),
        AutoAction.awaited("Shoot", Seconds.of(0.1), () -> logged("Shoot")),
        AutoAction.started("Take Drive", () -> logged("Take Drive", m_drive)),
        AutoAction.awaited("Take Drive Later", Seconds.of(0.1), () -> Command.noRequirements(coroutine -> {
          m_log.add("Take Drive Later");
          coroutine.await(logged("Take Drive", m_drive));
        }).named("Take Drive Later"))));
  }

  @AfterEach
  void tearDown() {
    m_runner.stop();
    m_scheduler.cancelAll();
    m_scheduler.run();
    FakeRobot.setEnabled(false);
    setAlliance(AllianceStationID.UNKNOWN);
  }

  private static void setAlliance(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  /** Runs until something stops it, and says when that starts and ends. */
  private Command logged(String name, Mechanism... mechanisms) {
    return Command.requiring(List.of(mechanisms)).executing(coroutine -> {
      m_log.add(name);
      coroutine.park();
    }).whenCanceled(() -> m_log.add(name + " stopped")).named(name);
  }

  private void start(AutoPlan.Step... steps) {
    m_auto = Command.noRequirements(coroutine -> m_runner.run(coroutine, new AutoPlan(List.of(steps))))
        .withPriority(AutoRunner.kAutoPriority)
        .named("Auto");
    m_scheduler.schedule(m_auto);
  }

  private static AutoPlan.Step drive(AutoPath path) {
    return new AutoPlan.Step.Drive(path, Optional.empty());
  }

  private void loopUntil(String what, BooleanSupplier condition) {
    double giveUpAt = Timer.getTimestamp() + 3.0;
    while (!condition.getAsBoolean()) {
      if (Timer.getTimestamp() > giveUpAt) {
        fail("Gave up waiting for " + what + ". So far: " + m_log);
      }
      loop();
    }
  }

  /** The order an opmode does things in: its own periodic, and then the scheduler. */
  private void loop() {
    m_runner.poll();
    m_scheduler.run();
    try {
      Thread.sleep(5);
    } catch (InterruptedException interrupted) {
      throw new IllegalStateException(interrupted);
    }
  }

  private void runToEnd() {
    loopUntil("the auto to finish", () -> !m_scheduler.isScheduledOrRunning(m_auto));
  }

  @Test
  void everyMarkerIsReachedIncludingTheOnesAtEitherEnd() {
    start(
        drive(path(
            "Out", kStart, kShootSpot, kPathSeconds,
            // Out of order, as they are in a file that was edited out of order.
            marker(kPathSeconds, "Shoot"), marker(0.0, "Intake"), marker(0.15, "Stow"))),
        drive(path("Back", kShootSpot, kStart, kPathSeconds)));
    runToEnd();

    assertEquals(
        List.of(
            "start Out", "Intake",
            // Both use the intake, so the second takes over from the first.
            "Intake stopped", "Stow",
            "end Out",
            "Shoot", "Shoot stopped",
            "start Back", "end Back"),
        m_log);
  }

  @Test
  void aMarkerPartWayStartsWhileThePathIsStillGoing() {
    start(drive(path("Out", kStart, kShootSpot, kPathSeconds, marker(0.15, "Intake"))));
    loopUntil("the marker", () -> m_log.contains("Intake"));

    assertTrue(m_lastSampleTime >= 0.14 && m_lastSampleTime < 0.25, "started at " + m_lastSampleTime);
    assertFalse(m_log.contains("end Out"));
  }

  @Test
  void anAwaitedActionHoldsUpTheNextStepForAsLongAsTheStepSays() {
    AutoPath path = path("Out", kStart, kShootSpot, 0.05, marker(0.05, "Shoot"));
    start(new AutoPlan.Step.Drive(path, Optional.of(Seconds.of(0.5))));

    loopUntil("the shot", () -> m_log.contains("Shoot"));
    double shotAt = Timer.getTimestamp();
    runToEnd();

    assertEquals(0.5, Timer.getTimestamp() - shotAt, 0.1, "and not the 0.1 s the action has by itself");
  }

  /** The catalog says there is one, so a dashboard would show the robot waiting. */
  @Test
  void aPathCanEndWithAWait() {
    double startedAt = Timer.getTimestamp();
    AutoPath path = path("Out", kStart, kShootSpot, 0.05, marker(0.05, "Wait"));
    start(new AutoPlan.Step.Drive(path, Optional.of(Seconds.of(0.4))));
    runToEnd();

    assertEquals(0.45, Timer.getTimestamp() - startedAt, 0.12);
  }

  @Test
  void anActionCanBeAStepOfItsOwn() {
    AutoAction wait = AutoAction.kWait;
    double startedAt = Timer.getTimestamp();
    start(new AutoPlan.Step.Stationary(wait, Seconds.of(0.3)), drive(path("Out", kStart, kShootSpot, 0.05)));
    runToEnd();

    assertEquals(List.of("start Out", "end Out"), m_log);
    assertEquals(0.35, Timer.getTimestamp() - startedAt, 0.12);
  }

  @Test
  void anActionThatNeedsTheDrivetrainMidPathIsLostAndNothingElseIs() {
    start(
        drive(path(
            "Out", kStart, kShootSpot, kPathSeconds,
            marker(0.05, "Take Drive"), marker(0.1, "Take Drive Later"), marker(0.15, "Intake"))),
        drive(path("Back", kShootSpot, kStart, kPathSeconds)));
    runToEnd();

    assertEquals(
        List.of("start Out", "Take Drive Later", "Intake", "end Out", "start Back", "end Back"), m_log);
  }

  @Test
  void anActionLeftRunningGivesTheDrivetrainBackToTheNextPath() {
    start(
        drive(path("Out", kStart, kShootSpot, 0.05, marker(0.05, "Take Drive"))),
        new AutoPlan.Step.Stationary(AutoAction.kWait, Seconds.of(0.1)),
        drive(path("Back", kShootSpot, kStart, 0.05)));
    runToEnd();

    assertEquals(
        List.of("start Out", "end Out", "Take Drive", "Take Drive stopped", "start Back", "end Back"), m_log);
  }

  @Test
  void anActionOutlivesThePathItIsOnAndStopsWithTheAuto() {
    start(drive(path("Out", kStart, kShootSpot, 0.05, marker(0.0, "Intake"))));
    runToEnd();
    for (int i = 0; i < 5; i++) {
      loop();
    }
    assertFalse(m_log.contains("Intake stopped"));

    m_runner.stop();
    assertTrue(m_log.contains("Intake stopped"));
  }

  @Test
  void theRobotIsPlacedAtTheStartOfTheFirstPathForItsAlliance() {
    setAlliance(AllianceStationID.RED_1);
    start(
        new AutoPlan.Step.Stationary(AutoAction.kWait, Seconds.of(0.05)),
        drive(path("Out", kStart, kShootSpot, 0.05)));
    loop();

    assertEquals(1, m_resets.size(), "before the first step, whatever that is");
    assertEquals(-kStart.getX(), m_resets.getFirst().getX(), 1e-9);
  }

  @Test
  void nothingIsDrivenUntilTheAllianceIsKnown() {
    setAlliance(AllianceStationID.UNKNOWN);
    start(drive(path("Out", kStart, kShootSpot, 0.05)));
    for (int i = 0; i < 20; i++) {
      loop();
    }
    assertEquals(List.of(), m_log);

    setAlliance(AllianceStationID.BLUE_1);
    runToEnd();
    assertEquals(List.of("start Out", "end Out"), m_log);
  }

  /** Not used by the plans above, but by every auto that is written by hand. */
  @Test
  void aHandWrittenAutoCanFollowAPathItself() {
    AutoPath path = path("Out", kStart, kShootSpot, 0.05, marker(0.05, "Shoot"));
    m_auto = Command.noRequirements((Coroutine coroutine) -> {
      m_runner.follow(coroutine, path, Optional.empty());
      m_log.add("next");
    }).withPriority(AutoRunner.kAutoPriority).named("By Hand");
    m_scheduler.schedule(m_auto);
    runToEnd();

    assertEquals(List.of("start Out", "end Out", "Shoot", "Shoot stopped", "next"), m_log);
  }
}
