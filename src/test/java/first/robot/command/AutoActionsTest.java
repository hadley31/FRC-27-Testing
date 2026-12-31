package first.robot.command;

import static first.robot.util.Constants.RobotGeometryConstants.kRobotLengthWithBumpers;
import static first.robot.util.Constants.RobotGeometryConstants.kRobotWidthWithBumpers;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import first.lib.auto.AutoAction;
import first.lib.auto.AutoCatalog;
import first.lib.auto.AutoPreset;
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

  @Test
  void everyPresetCanBeDriven() {
    for (AutoPreset preset : DynamicAutoMode.kPresets) {
      assertEquals("", s_catalog.parse(preset.steps()).rejection(), preset.name());
    }
  }
}
