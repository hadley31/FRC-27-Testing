package first.robot.oi;

import java.util.function.BooleanSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;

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
  public Trigger setModeToScoreAndIntake() {
    return m_controller.rightTrigger();
  }

  @Override
  public Trigger setModeToCloseShot() {
    return withoutLeftBumper(m_controller.a());
  }

  @Override
  public Trigger setModeToFullFieldPass() {
    return withoutLeftBumper(m_controller.x());
  }

  @Override
  public Trigger setModeToDefend() {
    return m_controller.leftBumper().and(m_controller.a());
  }

  @Override
  public Trigger unjam() {
    return withoutLeftBumper(m_controller.y());
  }

  @Override
  public Trigger feedRegardless() {
    return withoutLeftBumper(m_controller.b());
  }

  @Override
  public Trigger increaseFlywheelSpeed() {
    return m_controller.dpadUp();
  }

  @Override
  public Trigger decreaseFlywheelSpeed() {
    return m_controller.dpadDown();
  }

  @Override
  public Trigger aimFurtherLeft() {
    return m_controller.dpadLeft();
  }

  @Override
  public Trigger aimFurtherRight() {
    return m_controller.dpadRight();
  }

  @Override
  public Trigger toggleFixedTurretMode() {
    return m_controller.view();
  }

  @Override
  public Trigger resetHeading() {
    return m_controller.menu();
  }

  private Trigger withoutLeftBumper(Trigger button) {
    return new Trigger(new UnmodifiedPress(button, m_controller.leftBumper()));
  }

  /**
   * A button that means something else together with a modifier. True while it is held, unless the
   * modifier has been down at any point since it was pressed: letting go of the modifier first must not
   * turn the one into the other.
   */
  static final class UnmodifiedPress implements BooleanSupplier {
    private final BooleanSupplier m_button;
    private final BooleanSupplier m_modifier;
    private boolean m_modified = false;

    UnmodifiedPress(BooleanSupplier button, BooleanSupplier modifier) {
      m_button = button;
      m_modifier = modifier;
    }

    @Override
    public boolean getAsBoolean() {
      boolean down = m_button.getAsBoolean();
      m_modified = down && (m_modified || m_modifier.getAsBoolean());
      return down && !m_modified;
    }
  }

  @Override
  public Command rumbleCommand(double rumble, RumbleType... types) {
    return Command.noRequirements(coroutine -> {
      while (true) {
        setRumbles(rumble, types);
        coroutine.yield();
      }
    }).whenExited(() -> {
      setRumbles(0.0, types);
    }).named("Set Controller Rumble");
  }

  private void setRumbles(double rumble, RumbleType... types) {
    for (var type : types) {
      m_controller.getController().setRumble(type, rumble);
    }
  }
}
