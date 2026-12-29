package first.robot.oi;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.GenericHID.RumbleType;

public interface DriverControls {
  public double getDriveForward();

  public double getDriveLeft();

  public double getDriveRotate();

  Trigger setModeToStow();

  Trigger setModeToIntake();

  Trigger setModeToScore();

  /** Shoots with the intake still running, for clearing the floor on the move. */
  Trigger setModeToScoreAndIntake();

  /** A shot from up against the hub, whatever the robot thinks its position is. */
  Trigger setModeToCloseShot();

  /** A pass from the far end of the field, whatever the robot thinks its position is. */
  Trigger setModeToFullFieldPass();

  Trigger setModeToDefend();

  /** Held to back fuel out of the shooter. */
  Trigger unjam();

  /** Held to feed the shooter, ready or not. */
  Trigger feedRegardless();

  Trigger increaseFlywheelSpeed();

  Trigger decreaseFlywheelSpeed();

  Trigger aimFurtherLeft();

  Trigger aimFurtherRight();

  /**
   * Hands the aiming between the turret and the chassis. See {@code Tuning#kFixedTurretMode}.
   *
   * <p>A driver control as well as a dashboard toggle, because the reason to switch is usually
   * something only the driver can see -- a turret that has stopped responding, or a shot that keeps
   * missing to one side.
   */
  Trigger toggleFixedTurretMode();

  /**
   * Tells the robot it is facing straight away from the driver. See {@code RobotState#resetHeading}.
   *
   * <p>For when pushing forward stops meaning forward: after turning on without running an auto, or
   * once the gyro has drifted.
   */
  Trigger resetHeading();

  /**
   * Shakes the controller until canceled, so give it a timeout or bind it with {@code whileTrue}.
   *
   * @param rumble how hard, from 0 to 1
   * @param types which of the controller's motors to run. None are if this is left out
   */
  Command rumbleCommand(double rumble, RumbleType... types);
}
