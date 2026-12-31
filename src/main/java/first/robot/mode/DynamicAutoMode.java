package first.robot.mode;

import static first.robot.util.Constants.RobotGeometryConstants.kRobotLengthWithBumpers;
import static first.robot.util.Constants.RobotGeometryConstants.kRobotWidthWithBumpers;

import java.util.List;

import org.wpilib.command3.Coroutine;
import org.wpilib.opmode.Autonomous;

import first.lib.auto.AutoCatalog;
import first.lib.auto.AutoPlan;
import first.lib.auto.AutoPlanner;
import first.lib.auto.AutoPreset;
import first.robot.Robot;
import first.robot.util.FieldConstants;

/**
 * Runs the auto that was put together on the dashboard.
 *
 * <p>There is nothing to do here for a new path. Draw it in Choreo, starting and ending at the named poses
 * other paths use, and give its event markers the names in {@link first.robot.command.AutoActions}. The
 * dashboard then offers it wherever it fits. A path can be the first one if it starts at rest on the
 * starting line.
 *
 * <p>Draw paths on the left side of the field, as the dashboard can mirror them. If a path goes to something
 * that only one side has, such as the depot or the outpost, draw it on that side, and put a marker called
 * {@link first.lib.auto.AutoPath#kNoMirrorMarker No Mirror} on it. It is then only offered there.
 */
@Autonomous(name = "Dynamic Auto", description = "Runs the auto that is on the dashboard's Auto tab")
public class DynamicAutoMode extends AutoMode {
  /** The first one is what runs until a dashboard says otherwise. */
  public static final List<AutoPreset> kPresets = List.of(
      new AutoPreset(
          "Two Trench Passes",
          "LeftTrenchFuelBumpShoot",
          "LeftBumpShootToLeftStartTrench",
          "LeftTrenchFuelBumpShootSecondPass",
          "LeftBumpShootToLeftStartTrench"));

  private final AutoPlanner m_planner;
  private AutoPlan m_plan;

  public DynamicAutoMode(Robot robot) {
    super(robot);

    AutoCatalog catalog = AutoCatalog.load(
        actions(),
        pose -> FieldConstants.isOnStartingLine(pose, kRobotLengthWithBumpers, kRobotWidthWithBumpers));
    m_planner = new AutoPlanner(
        robot.autoSelection, catalog, kPresets, FieldConstants.AUTO_LENGTH);
  }

  @Override
  public void disabledPeriodic() {
    m_planner.poll();
  }

  @Override
  public void start() {
    m_plan = m_planner.start();
    super.start();
  }

  @Override
  protected void run(Coroutine coroutine) {
    run(coroutine, m_plan);
  }

  @Override
  public void close() {
    m_planner.close();
  }
}
