package first.robot.mode;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Coroutine;
import org.wpilib.opmode.Autonomous;

import first.robot.Robot;

/** Shoots the fuel the robot starts with, from wherever it was placed. Needs nothing from the dashboard. */
@Autonomous(name = "Shoot Preload", description = "Shoots from where the robot stands, and stays there")
public class ShootPreloadAutoMode extends AutoMode {
  public ShootPreloadAutoMode(Robot robot) {
    super(robot);
  }

  @Override
  protected void run(Coroutine coroutine) {
    coroutine.await(m_commands.autoAimAndShoot().withTimeout(Seconds.of(5)));
  }
}
