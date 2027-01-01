package first.robot.mode;

import static first.robot.mode.SimulatedRobot.disable;
import static first.robot.mode.SimulatedRobot.enable;
import static first.robot.mode.SimulatedRobot.onRobot;
import static first.robot.mode.SimulatedRobot.robot;
import static first.robot.mode.SimulatedRobot.select;
import static first.robot.mode.SimulatedRobot.sleep;
import static first.robot.mode.SimulatedRobot.waitFor;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RPM;

import java.util.List;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

import first.robot.util.Tuning;

/** Drives whole autos with the whole robot program in simulation, picked the way a dashboard picks them. */
class AutoModeTest {
  private static final NetworkTableInstance s_inst = NetworkTableInstance.getDefault();
  private static final String kPlan = "/Tunables/Auto/Plan";
  private static final String kSide = "/Tunables/Auto/Side";
  private static final String kOutputs = "/AdvantageKit/RealOutputs/Auto/";

  /** Where the first path starts and ends, for the blue alliance and on the left. */
  private static final Translation2d kStart = new Translation2d(3.85, -3.38);
  private static final Translation2d kShootSpot = new Translation2d(5.58, -1.47);

  /** What somebody had picked in the simulator, as these tests share its saved values. */
  private static String[] s_planBefore;
  private static String s_sideBefore;

  @BeforeAll
  static void startRobot() {
    SimulatedRobot.start();
    s_planBefore = strings(kPlan);
    s_sideBefore = string(kSide);
  }

  @AfterAll
  static void stopRobot() throws InterruptedException {
    disable();
    pickSide(s_sideBefore);
    pick(s_planBefore);
    sleep(1500);
    SimulatedRobot.stop();
  }

  @BeforeEach
  void setUp() {
    setAlliance(AllianceStationID.BLUE_1);
    pickSide("Left");
    // Somewhere no path starts, so that it shows whether the robot is put where the auto starts.
    onRobot(() -> robot().state.resetPose(new Pose2d(7.0, 0.0, Rotation2d.ZERO)));
    // Or the last shot of the test before this one would pass for the first of this one.
    waitFor("the feeder to stop", 3, () -> Math.abs(feederRpm()) < 100);
  }

  @AfterEach
  void tearDown() {
    disable();
    onRobot(() -> Tuning.kFixedTurretMode.set(false));
  }

  @Test
  void theMarkersOnAPathWorkTheRobotWhileItDrives() {
    select(RobotMode.AUTONOMOUS, "Dynamic Auto");
    pick("LeftTrenchFuelBumpShoot(2)", "LeftBumpShootToLeftStartTrench", "Wait(0.5)");
    waitFor("the auto to be accepted", 5, () -> strings(kOutputs + "ActivePlan").length == 3);
    assertEquals("Editable", string(kOutputs + "State"));

    enable();
    waitFor("the robot to be put at the start", 1, () -> distanceTo(kStart) < 0.3);
    waitFor("the intake to go down", 1, () -> isIntakeAt(0));
    assertEquals("Running", string(kOutputs + "State"));
    assertEquals(0, currentStep());

    waitFor("the shot, and with it the end of the path", 6, () -> feederRpm() > 1500);
    assertTrue(distanceTo(kShootSpot) < 0.3, "shooting from " + pose());
    assertTrue(isIntakeAt(40), "stowed for the shot");
    assertEquals(0, currentStep());

    waitFor("the next path", 3, () -> currentStep() == 1);
    waitFor("the feeder to stop", 1, () -> Math.abs(feederRpm()) < 100);
    waitFor("the auto to finish", 4, () -> currentStep() == 3);
    assertTrue(distanceTo(kStart) < 0.3, "back at " + pose());
  }

  @Test
  void theChassisAimsBetweenPathsAndTheMirroredAutoRunsOnTheOtherAlliance() {
    setAlliance(AllianceStationID.RED_1);
    pickSide("Right");
    onRobot(() -> Tuning.kFixedTurretMode.set(true));
    select(RobotMode.AUTONOMOUS, "Dynamic Auto");
    pick("LeftTrenchFuelBumpShoot(1.5)", "LeftBumpShootToLeftStartTrench");
    waitFor("the auto to be accepted", 5, () -> strings(kOutputs + "ActivePlan").length == 2
        && string(kOutputs + "ActiveSide").equals("Right"));

    // Mirroring changes the sign of Y, and the other alliance is half a turn round.
    Translation2d start = new Translation2d(-kStart.getX(), kStart.getY());
    enable();
    waitFor("the robot to be put at the start", 1, () -> distanceTo(start) < 0.3);
    // Until the auto says so itself, this is the step the one before it got to.
    waitFor("the first path", 1, () -> currentStep() == 0);
    waitFor("the next path, once the chassis has aimed the shot", 8, () -> currentStep() == 1);
    waitFor("the auto to finish", 4, () -> currentStep() == 2);
    assertTrue(distanceTo(start) < 0.3, "back at " + pose());
  }

  /** The outpost is only on the right, and the robot waits there. */
  @Test
  void aPathThatCannotBeMirroredIsDrivenWhereItWasDrawn() {
    pickSide("Right");
    select(RobotMode.AUTONOMOUS, "Dynamic Auto");
    pick("LeftBumpStartShoot(0.5)", "RightBumpToOutpost(1.5)", "OutpostRightBumpShoot(0.5)");
    waitFor("the auto to be accepted", 5, () -> strings(kOutputs + "ActivePlan").length == 3
        && string(kOutputs + "ActiveSide").equals("Right"));

    Translation2d outpost = new Translation2d(7.85, 3.36);
    enable();
    waitFor("the outpost", 5, () -> distanceTo(outpost) < 0.15);
    sleep(1000);
    assertTrue(distanceTo(outpost) < 0.15, "waiting at " + pose());
    waitFor("the auto to finish", 6, () -> currentStep() == 3);
    assertTrue(distanceTo(new Translation2d(kShootSpot.getX(), -kShootSpot.getY())) < 0.3, "back at " + pose());
  }

  @Test
  void anAutoStaysOnTheSideThatHasAllOfIt() {
    select(RobotMode.AUTONOMOUS, "Dynamic Auto");
    pick("CenterStartDepotShoot(0.5)");
    waitFor("the auto to be accepted", 5,
        () -> List.of(strings(kOutputs + "ActivePlan")).equals(List.of("CenterStartDepotShoot(0.5)"))
            && string(kOutputs + "ActiveSide").equals("Left"));

    pickSide("Right");
    waitFor("the auto to be turned down", 5, () -> !string(kOutputs + "RejectionReason").isEmpty());
    assertTrue(string(kOutputs + "RejectionReason").contains("only works on the left"));
    assertEquals("Left", string(kOutputs + "ActiveSide"));
    // The dashboard is shown the side it asked for, to see what is wrong with it.
    assertTrue(string(kOutputs + "Catalog").startsWith("{\"side\":\"Right\""));

    enable();
    waitFor("the dashboard to be shown the side that runs", 2,
        () -> string(kOutputs + "Catalog").startsWith("{\"side\":\"Left\""));
    waitFor("the depot", 5, () -> distanceTo(new Translation2d(7.62, -1.93)) < 0.15);
    waitFor("the auto to finish", 6, () -> currentStep() == 1);
    assertTrue(distanceTo(kShootSpot) < 0.3, "back at " + pose());
  }

  @Test
  void anAutoThatWasCutShortStartsOverTheNextTime() {
    select(RobotMode.AUTONOMOUS, "Dynamic Auto");
    pick("LeftTrenchFuelBumpShoot");
    waitFor("the auto to be accepted", 5, () -> strings(kOutputs + "ActivePlan").length == 1);

    for (int run = 0; run < 2; run++) {
      enable();
      waitFor("the intake to go down", 2, () -> isIntakeAt(0));
      sleep(1000);
      assertTrue(distanceTo(kStart) > 0.3, "it is on its way");

      disable();
      waitFor("the auto to be editable again", 2, () -> string(kOutputs + "State").equals("Editable"));
      onRobot(() -> robot().intakePivot.setTarget(Degrees.of(40)));
    }
  }

  @Test
  void anAutoThatCannotBeDrivenIsTurnedDown() {
    select(RobotMode.AUTONOMOUS, "Dynamic Auto");
    pick("LeftTrenchFuelBumpShoot", "Wait");
    waitFor("the auto to be accepted", 5, () -> strings(kOutputs + "ActivePlan").length == 2);

    pick("LeftBumpShootToLeftStartTrench");
    waitFor("the auto to be turned down", 5, () -> !string(kOutputs + "RejectionReason").isEmpty());
    assertTrue(string(kOutputs + "RejectionReason").contains("cannot be the first path"));
    assertArrayEquals(
        new String[] {"LeftTrenchFuelBumpShoot", "Wait"}, strings(kOutputs + "ActivePlan"));
  }

  @Test
  void anAutoOfItsOwnNeedsNothingFromTheDashboard() {
    onRobot(() -> robot().state.resetPose(new Pose2d(6.0, 2.0, Rotation2d.ZERO)));
    select(RobotMode.AUTONOMOUS, "Shoot Preload");
    waitFor("the dashboard to be told", 5, () -> string(kOutputs + "State").equals("Unselected"));

    enable();
    waitFor("the shot", 5, () -> feederRpm() > 1500);
    waitFor("the shot to be over", 6, () -> Math.abs(feederRpm()) < 100);
    assertTrue(distanceTo(new Translation2d(6.0, 2.0)) < 0.1);
  }

  // MARK: - Reading the robot

  private static Pose2d pose() {
    return robot().state.getRobotPose();
  }

  private static double distanceTo(Translation2d there) {
    return pose().getTranslation().getDistance(there);
  }

  private static double feederRpm() {
    return robot().feeder.getCurrentMeasurement().in(RPM);
  }

  private static boolean isIntakeAt(double degrees) {
    return robot().intakePivot.getTarget()
        .filter(angle -> Math.abs(angle.in(Degrees) - degrees) < 0.01).isPresent();
  }

  private static long currentStep() {
    try (var subscriber = s_inst.getIntegerTopic(kOutputs + "CurrentStep").subscribe(-1)) {
      return subscriber.get();
    }
  }

  private static String string(String topic) {
    try (var subscriber = s_inst.getStringTopic(topic).subscribe("")) {
      return subscriber.get();
    }
  }

  private static String[] strings(String topic) {
    try (var subscriber = s_inst.getStringArrayTopic(topic).subscribe(new String[0])) {
      return subscriber.get();
    }
  }

  // MARK: - Picking an auto

  private static void setAlliance(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.notifyNewData();
  }

  private static void pick(String... steps) {
    try (var publisher = s_inst.getStringArrayTopic(kPlan).publish()) {
      publisher.set(steps);
    }
  }

  private static void pickSide(String side) {
    try (var publisher = s_inst.getStringTopic(kSide).publish()) {
      publisher.set(side);
    }
  }
}
