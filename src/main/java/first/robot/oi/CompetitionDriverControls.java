package first.robot.oi;

import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;

import first.robot.util.Constants;
import first.robot.util.SwerveInputStream;

public class CompetitionDriverControls implements DriverControls {
  private final CommandXboxController m_controller;

  public CompetitionDriverControls(CommandXboxController controller) {
    m_controller = controller;
  }

  public CompetitionDriverControls(int port) {
    this(new CommandXboxController(port));
  }

  public double getDriveForward() {
    return SwerveInputStream.applyControllerStickMapping(m_controller.getLeftY(), Constants.kControllerDeadband);
  }

  public double getDriveLeft() {
    return SwerveInputStream.applyControllerStickMapping(m_controller.getLeftX(), Constants.kControllerDeadband);
  }

  public double getDriveRotate() {
    return SwerveInputStream.applyControllerStickMapping(m_controller.getRightX(), Constants.kControllerDeadband);
  }

  @Override
  public Trigger setModeToStow() {
    return m_controller.leftBumper();
  }

  @Override
  public Trigger setModeToIntake() {
    return m_controller.leftTrigger();
  }

  @Override
  public Trigger setModeToScore() {
    return m_controller.rightBumper();
  }

  @Override
  public Trigger toggleFixedTurretMode() {
    return m_controller.view();
  }

  @Override
  public Trigger resetHeading() {
    return m_controller.menu();
  }
}
