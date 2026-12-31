package first.robot.command;

import static org.wpilib.units.Units.Seconds;

import java.util.List;

import first.lib.auto.AutoAction;

/**
 * What an event marker in Choreo can ask the robot to do. The name here is the name to give the marker.
 *
 * <p>To add one, add a line. An action that is {@code started} runs while the robot drives on, until
 * something else needs the same mechanism. One that is {@code awaited} holds up the next path until it is
 * over, and can also be a step of its own on the dashboard.
 *
 * <p>Two more names work on any path: {@code Wait}, which is {@link AutoAction#kWait}, and {@code No Mirror},
 * which is not an action. See {@link first.lib.auto.AutoPath#kNoMirrorMarker}.
 */
public final class AutoActions {
  private AutoActions() {
  }

  public static List<AutoAction> all(RobotCommandFactory commands) {
    return List.of(
        AutoAction.started("Intake", commands::intakeFuel),
        AutoAction.started("Stow Intake", commands::stowIntake),
        AutoAction.started("Stow", commands::stowAllMechanisms),
        // The robot cannot tell when it has run out of fuel, so a shot always takes this long.
        AutoAction.awaited("Shoot", Seconds.of(5), commands::autoAimAndShoot));
  }
}
