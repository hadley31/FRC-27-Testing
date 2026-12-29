package first.robot.oi;

import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;

/**
 * A second controller for someone to correct the shot with while the driver drives. The robot plays the
 * same without it.
 */
public class TrimControls {
  private final CommandXboxController m_controller;

  public TrimControls(int port) {
    m_controller = new CommandXboxController(port);
  }

  public Trigger increaseFlywheelSpeed() {
    return m_controller.rightTrigger();
  }

  public Trigger decreaseFlywheelSpeed() {
    return m_controller.leftTrigger();
  }

  public Trigger increaseHoodAngle() {
    return m_controller.dpadUp();
  }

  public Trigger decreaseHoodAngle() {
    return m_controller.dpadDown();
  }

  /** Leads the target by more while the robot is moving. */
  public Trigger increaseTimeOfFlight() {
    return m_controller.rightBumper();
  }

  public Trigger decreaseTimeOfFlight() {
    return m_controller.leftBumper();
  }
}
