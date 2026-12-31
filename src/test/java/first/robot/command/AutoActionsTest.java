package first.robot.command;

import static first.robot.util.Constants.RobotGeometryConstants.kRobotLengthWithBumpers;
import static first.robot.util.Constants.RobotGeometryConstants.kRobotWidthWithBumpers;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.List;
import java.util.Optional;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import first.lib.auto.AutoAction;
import first.lib.auto.AutoCatalog;
import first.lib.auto.AutoPath;
import first.lib.auto.AutoPreset;
import first.lib.auto.AutoSide;
import first.robot.FakeRobot;
import first.robot.mechanism.drive.DriveHeadingController;
import first.robot.mode.DynamicAutoMode;
import first.robot.util.Constants;
import first.robot.util.FieldConstants;
import first.robot.util.SwerveInputStream;

/**
 * Checks the paths in the deploy directory against the code. If this fails after a change in Choreo, what
 * it says is what is wrong with the path.
 */
class AutoActionsTest {
  private static AutoCatalog s_catalog;

  @BeforeAll
  static void loadPaths() {
    FakeRobot.initializeHal();
    var robot = new FakeRobot();
    List<AutoAction> actions = AutoActions.all(new RobotCommandFactory(
        robot.state,
        robot.drive,
        robot.turret,
        robot.hood,
        robot.flywheel,
        robot.feeder,
        robot.indexer,
        robot.intakePivot,
        robot.intakeRollers,
        SwerveInputStream.of(
            robot.state::getRobotPose,
            new DriveHeadingController(
                Constants.DriveConstants.kMaxAngularVelocity, "Test/AutoActions"))));
    s_catalog = AutoCatalog.load(
        actions,
        pose -> FieldConstants.isOnStartingLine(pose, kRobotLengthWithBumpers, kRobotWidthWithBumpers));
  }

  /** Such as a marker that is misspelled, or a path that does not start where any other ends. */
  @Test
  void nothingIsWrongWithAnyPath() {
    assertFalse(s_catalog.paths().isEmpty());
    assertEquals(List.of(), s_catalog.problems());
  }

  /** On one side at least. A preset with the depot in it only works on the left. */
  @Test
  void everyPresetCanBeDriven() {
    for (AutoPreset preset : DynamicAutoMode.kPresets) {
      List<String> rejections = Arrays.stream(AutoSide.values())
          .map(side -> s_catalog.parse(preset.steps(), side).rejection())
          .toList();
      assertTrue(rejections.contains(""), preset.name() + ": " + rejections);
    }
  }

  /** Mirrored, the path to the depot would drive the robot into the outpost, and the other way round. */
  @Test
  void pathsToWhatOnlyOneSideHasStayOnThatSide() {
    for (AutoPath path : s_catalog.paths()) {
      if (path.name().contains("Depot")) {
        assertEquals(Optional.of(AutoSide.LEFT), path.onlySide(), path.name());
      }
      if (path.name().contains("Outpost")) {
        assertEquals(Optional.of(AutoSide.RIGHT), path.onlySide(), path.name());
      }
    }
  }
}
