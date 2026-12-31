package first.lib.auto;

import static first.lib.auto.TestPaths.kShootSpot;
import static first.lib.auto.TestPaths.kStart;
import static first.lib.auto.TestPaths.loaded;
import static first.lib.auto.TestPaths.marker;
import static first.lib.auto.TestPaths.path;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Seconds;

import java.util.List;
import java.util.Optional;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import first.lib.auto.AutoPaths.LoadedPath;

/** Pins which paths may follow which, and which lists of steps make an auto. */
class AutoCatalogTest {
  private static final AutoAction kIntake = AutoAction.started("Intake", AutoCatalogTest::nothing);
  private static final AutoAction kShoot = AutoAction.awaited("Shoot", Seconds.of(5), AutoCatalogTest::nothing);

  private static final AutoPath kOut = path("Out", kStart, kShootSpot, 2.0);
  private static final AutoPath kBack = path("Back", kShootSpot, 0.0, kStart, 2.0, 1.0);
  private static final AutoPath kRollingOut = path("RollingOut", kStart, 2.0, kShootSpot, 0.0, 2.0);

  @BeforeAll
  static void initializeHal() {
    HAL.initialize();
  }

  private static Command nothing() {
    return Command.noRequirements(Coroutine::park).named("Nothing");
  }

  private static AutoCatalog catalog(AutoPath... paths) {
    return new AutoCatalog(loaded(paths), List.of(kIntake, kShoot), AutoCatalogTest::isStart);
  }

  private static boolean isStart(Pose2d pose) {
    return pose.getTranslation().getDistance(kStart.getTranslation()) < 0.5;
  }

  private static void assertRejected(String reason, AutoCatalog.Result result) {
    assertEquals(Optional.empty(), result.plan());
    assertTrue(result.rejection().contains(reason), "said instead: " + result.rejection());
  }

  @Test
  void aPathIsOfferedWhereItsStartMatchesTheEndBefore() {
    AutoCatalog catalog = catalog(kOut, kBack, kRollingOut);

    assertEquals(List.of(kBack), catalog.successors(kOut));
    // The way back arrives at 2 m/s, which only the path that starts at 2 m/s can take over from.
    assertEquals(List.of(kRollingOut), catalog.successors(kBack));
    assertEquals(List.of(), catalog.problems());
  }

  @Test
  void anAutoStartsAtRestOnTheStartingLine() {
    // One starts in the right place but moving, and the other at rest in the wrong place.
    assertEquals(List.of(kOut), catalog(kOut, kBack, kRollingOut).openers());
  }

  @Test
  void stepsThatFitTogetherMakeAnAuto() {
    AutoPlan plan = catalog(kOut, kBack, kRollingOut)
        .parse(List.of("Shoot", "Out", "Wait(1.5)", "Back", "RollingOut(3)"))
        .plan().orElseThrow();

    assertEquals(
        List.of(
            new AutoPlan.Step.Perform(kShoot, Seconds.of(5)),
            new AutoPlan.Step.Drive(kOut, Optional.empty()),
            new AutoPlan.Step.Perform(AutoAction.kWait, Seconds.of(1.5)),
            new AutoPlan.Step.Drive(kBack, Optional.empty()),
            new AutoPlan.Step.Drive(kRollingOut, Optional.of(Seconds.of(3)))),
        plan.steps());
    assertEquals(Optional.of(kOut), plan.firstPath(), "the robot is placed for the first path");
  }

  @Test
  void noStepsAreAnAutoThatDoesNothing() {
    assertEquals(List.of(), catalog(kOut).parse(List.of()).plan().orElseThrow().steps());
  }

  @Test
  void stepsThatDoNotFitTogetherAreTurnedDownWithAReason() {
    AutoCatalog catalog = catalog(kOut, kBack);

    assertRejected("Step 1: 'Back' cannot be the first path", catalog.parse(List.of("Back")));
    assertRejected("Step 2: 'Out' does not start where 'Out' ends", catalog.parse(List.of("Out", "Out")));
    assertRejected(
        "Step 3: 'Out' does not start where 'Out' ends", catalog.parse(List.of("Out", "Shoot", "Out")));
    assertRejected("no path or action called 'Uot'", catalog.parse(List.of("Uot")));
    assertRejected("only works as a marker", catalog.parse(List.of("Intake")));
    assertRejected("more than 0 seconds", catalog.parse(List.of("Wait(0)")));
  }

  @Test
  void aPathCanHaveBracketsInItsName() {
    AutoPath copy = path("Out (2)", kStart, kShootSpot, 2.0);
    AutoCatalog catalog = catalog(kOut, copy);

    assertEquals(
        List.of(new AutoPlan.Step.Drive(copy, Optional.empty())),
        catalog.parse(List.of("Out (2)")).plan().orElseThrow().steps());
  }

  @Test
  void whatIsWrongWithAPathIsReported() {
    AutoPath misspelled = path("Misspelled", kStart, kShootSpot, 2.0, marker(1.0, "Shot"));
    AutoPath stranded = path("Stranded", kShootSpot, 1.0, kStart, 0.0, 2.0);
    AutoPath unreadable = new AutoPath(
        "Unreadable", new Trajectory<SwerveSample>("Unreadable", List.of(), List.of(), List.of()));

    AutoCatalog catalog = new AutoCatalog(
        List.of(
            new LoadedPath(misspelled, 0),
            new LoadedPath(stranded, 0),
            new LoadedPath(unreadable, 0),
            new LoadedPath(kOut, 1)),
        List.of(kIntake, kShoot),
        AutoCatalogTest::isStart);

    assertEquals(4, catalog.problems().size(), catalog.problems().toString());
    assertTrue(catalog.problems().get(0).startsWith("'Misspelled' has a marker called 'Shot'"));
    assertTrue(catalog.problems().get(1).startsWith("'Unreadable' could not be read"));
    assertTrue(catalog.problems().get(2).startsWith("'Out' has a marker without a time"));
    assertTrue(catalog.problems().get(3).startsWith("'Stranded' cannot be used"));

    // A marker that means nothing is no reason to lose the path.
    assertEquals(List.of(misspelled, stranded, kOut), catalog.paths());
  }

  @Test
  void twoActionsCannotShareAName() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new AutoCatalog(List.of(), List.of(kShoot, kShoot), AutoCatalogTest::isStart));
  }

  @Test
  void aPathDrivenOnTheOtherSideSwapsLeftAndRightInItsName() {
    AutoPath path = path("LeftTrenchToRightBump2", kStart, kShootSpot, 1.0);

    assertEquals("Left Trench To Right Bump2", path.label(false));
    assertEquals("Right Trench To Left Bump2", path.label(true));
  }

  @Test
  void mirroringMovesAPathAcrossTheFieldAndLeavesItsMarkersAlone() {
    AutoPath path = path("Path", kStart, kShootSpot, 1.0, marker(0.5, "Intake"));
    Pose2d start = path.mirrored().trajectory().getInitialPose(false).orElseThrow();

    assertEquals(kStart.getX(), start.getX(), 1e-9);
    assertEquals(-kStart.getY(), start.getY(), 1e-9);
    assertEquals(path.markers(), path.mirrored().markers());
  }
}
