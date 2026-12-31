package first.lib.auto;

import static first.lib.auto.TestPaths.kShootSpot;
import static first.lib.auto.TestPaths.kStart;
import static first.lib.auto.TestPaths.loaded;
import static first.lib.auto.TestPaths.marker;
import static first.lib.auto.TestPaths.path;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Seconds;

import java.util.Arrays;
import java.util.List;
import java.util.Optional;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.AlertSim;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;

import first.lib.tuning.TunableServer;

/** Pins what the robot makes of the auto a dashboard asks for, and what it does when it is no good. */
class AutoPlannerTest {
  private static final String kPlanTopic = "/Tunables/Auto/Plan";
  private static final String kSideTopic = "/Tunables/Auto/Side";

  private static final AutoPath kOut = path(
      "LeftOut", kStart, kShootSpot, 2.0, marker(0.0, "Intake"), marker(2.0, "Shoot"), marker(2.0, "Shot"));
  private static final AutoPath kBack = path("LeftBack", kShootSpot, kStart, 1.0);
  /** Only on the left. */
  private static final AutoPath kDepot = new AutoPath(
      "Depot", path("Depot", kShootSpot, kShootSpot, 1.0).trajectory(), false);
  private static final List<String> kDefault = List.of("LeftOut");

  private static TunableServer s_server;

  private final AutoCatalog m_catalog = new AutoCatalog(
      loaded(kOut, kBack, kDepot),
      List.of(
          AutoAction.started("Intake", AutoPlannerTest::nothing),
          AutoAction.awaited("Shoot", Seconds.of(5), AutoPlannerTest::nothing)),
      pose -> pose.getTranslation().getDistance(kStart.getTranslation()) < 0.5);

  private AutoPlanner m_planner;

  @BeforeAll
  static void startServer() {
    assertTrue(HAL.initialize(), "HAL failed to initialize");
    DriverStationBackend.refreshData();
    s_server = new TunableServer();
  }

  @AfterAll
  static void stopServer() {
    s_server.close();
  }

  @BeforeEach
  void setUp() {
    s_server.wipe();
    switchOn(kDefault);
  }

  @AfterEach
  void tearDown() {
    m_planner.close();
  }

  private static Command nothing() {
    return Command.noRequirements(Coroutine::park).named("Nothing");
  }

  /** What happens as the robot starts and the opmode is selected. */
  private void switchOn(List<String> defaultSteps) {
    m_planner = new AutoPlanner(
        new AutoSelection("Auto", defaultSteps),
        m_catalog,
        List.of(new AutoPreset("There And Back", "LeftOut", "LeftBack"), new AutoPreset("Broken", "LeftBack")),
        Seconds.of(20));
    s_server.update();
    m_planner.poll();
  }

  private void restart(List<String> defaultSteps) {
    m_planner.close();
    s_server.reboot();
    switchOn(defaultSteps);
  }

  private void pick(String... steps) {
    s_server.edit(kPlanTopic, steps);
    m_planner.poll();
  }

  private void pickSide(String side) {
    s_server.edit(kSideTopic, side);
    m_planner.poll();
  }

  /** The names of the paths that would be driven. */
  private List<String> paths() {
    return m_planner.start().steps().stream()
        .filter(step -> step instanceof AutoPlan.Step.Drive)
        .map(step -> ((AutoPlan.Step.Drive) step).path().name())
        .toList();
  }

  private static Optional<String> alert(String name) {
    return Arrays.stream(AlertSim.getActive())
        .filter(info -> info.id.equals("Auto: " + name))
        .map(info -> info.text)
        .findFirst();
  }

  @Test
  void theAutoInCodeRunsUntilADashboardPicksAnother() {
    assertEquals(List.of("LeftOut"), paths());

    pick("LeftOut", "LeftBack", "LeftOut");
    assertEquals(List.of("LeftOut", "LeftBack", "LeftOut"), paths());
    assertEquals(Optional.empty(), alert("rejected"));
  }

  @Test
  void whatWasPickedIsStillThereAfterARestart() {
    pick("Wait(2)", "LeftOut", "LeftBack");
    pickSide("Right");
    s_server.edit("/Tunables/Auto/Favorites", "[{\"name\":\"Ours\"}]");

    restart(kDefault);

    AutoPlan plan = m_planner.start();
    assertEquals(3, plan.steps().size());
    assertEquals(3.0, startY(plan), 1e-9, "on the right");
    try (var favorites = NetworkTableInstance.getDefault()
        .getStringTopic("/Tunables/Auto/Favorites").subscribe("")) {
      assertEquals("[{\"name\":\"Ours\"}]", favorites.get());
    }
  }

  @Test
  void anAutoNobodyChangedDoesNotHideANewOneInCode() {
    pick("LeftOut", "LeftBack");
    pick("LeftOut");

    restart(List.of("LeftOut", "LeftBack"));

    assertEquals(List.of("LeftOut", "LeftBack"), paths());
  }

  @Test
  void stepsThatMakeNoAutoLeaveTheLastOneThatDid() {
    pick("LeftOut", "LeftBack");
    pick("LeftOut", "LeftOut");

    assertEquals(List.of("LeftOut", "LeftBack"), paths());
    assertTrue(alert("rejected").orElseThrow().contains("'LeftOut' does not start where 'LeftOut' ends"));

    pick("LeftOut");
    assertEquals(Optional.empty(), alert("rejected"));
  }

  /** As happens when a path is redrawn or renamed after somebody picked it. */
  @Test
  void aSavedAutoThatStoppedWorkingLeavesTheOneInCode() {
    pick("LeftOut", "Gone");

    restart(kDefault);

    assertEquals(List.of("LeftOut"), paths());
    assertTrue(alert("rejected").orElseThrow().contains("no path or action called 'Gone'"));
  }

  @Test
  void theRightSideIsTheLeftOneMirrored() {
    assertEquals(-3.0, startY(m_planner.start()), 1e-9);

    pickSide("Right");
    assertEquals(3.0, startY(m_planner.start()), 1e-9);

    pickSide("Middle");
    assertEquals(3.0, startY(m_planner.start()), 1e-9, "the side stays what it was");
    assertTrue(alert("rejected").orElseThrow().contains("not 'Middle'"));
  }

  @Test
  void anAutoWithAPathTheOtherSideDoesNotHaveStaysOnItsOwn() {
    pick("LeftOut", "Depot");
    pickSide("Right");

    assertTrue(alert("rejected").orElseThrow().contains("'Depot' cannot be mirrored"));
    assertEquals(-3.0, startY(m_planner.start()), 1e-9);

    pick("LeftOut", "LeftBack");
    assertEquals(Optional.empty(), alert("rejected"));
    assertEquals(3.0, startY(m_planner.start()), 1e-9);
  }

  /** The robot is standing on the side that was picked, so that is the better one to fall back to. */
  @Test
  void theLastAutoThatWorkedMovesToTheSideThatWasPicked() {
    pick("LeftOut", "LeftOut");
    pickSide("Right");

    assertEquals(3.0, startY(m_planner.start()), 1e-9);
  }

  private static double startY(AutoPlan plan) {
    return plan.firstPath().orElseThrow().trajectory().getInitialPose(false).orElseThrow().getY();
  }

  /** The robot restarts in the middle of auto, and never gets to be disabled first. */
  @Test
  void theAutoIsThereEvenIfTheRobotWasNeverDisabled() {
    m_planner.close();
    m_planner = new AutoPlanner(new AutoSelection("Second", kDefault), m_catalog, List.of(), Seconds.of(20));

    assertEquals(List.of("LeftOut"), paths());
  }

  @Test
  void whatIsWrongInTheCodeRaisesAnAlert() {
    String problems = alert("problems").orElseThrow();

    assertTrue(problems.contains("'LeftOut' has a marker called 'Shot'"), problems);
    assertTrue(problems.contains("Preset 'Broken' does not work. Step 1: 'LeftBack' cannot be"), problems);
  }

  @Test
  void theDashboardIsToldWhatThereIsAndWhereItIs() {
    JsonObject json = describe(AutoSide.LEFT, Optional.of(Alliance.BLUE));
    assertEquals("Left", json.get("side").getAsString());
    assertEquals(20.0, json.get("autoSeconds").getAsDouble());
    assertEquals("[\"wrong\"]", json.get("problems").toString());
    assertEquals(
        "[{\"name\":\"There And Back\",\"steps\":[\"LeftOut\",\"LeftBack\"]}]", json.get("presets").toString());
    // Only what can be a step of its own.
    assertEquals(
        "[{\"id\":\"Shoot\",\"seconds\":5.0},{\"id\":\"Wait\",\"seconds\":1.0}]", json.get("actions").toString());

    JsonObject out = json.getAsJsonArray("paths").get(0).getAsJsonObject();
    assertEquals("LeftOut", out.get("id").getAsString());
    assertEquals("Left Out", out.get("label").getAsString());
    assertTrue(out.get("opens").getAsBoolean());
    assertEquals("[\"LeftBack\",\"Depot\"]", out.get("next").toString());
    assertEquals("[[4.0,-3.0,0.0],[6.0,-1.0,1.57]]", out.get("points").toString());
    assertFalse(out.has("onlySide"));
    assertEquals(
        "{\"action\":\"Shoot\",\"at\":2.0,\"known\":true,\"waits\":5.0,\"x\":6.0,\"y\":-1.0}",
        out.getAsJsonArray("markers").get(1).toString());
    assertEquals(
        "{\"action\":\"Shot\",\"at\":2.0,\"known\":false,\"x\":6.0,\"y\":-1.0}",
        out.getAsJsonArray("markers").get(2).toString());
  }

  @Test
  void thePathsAreDrawnWhereTheRobotWillDriveThem() {
    // Mirrored for the side, and then turned half way round for the alliance.
    JsonObject out = describe(AutoSide.RIGHT, Optional.of(Alliance.RED))
        .getAsJsonArray("paths").get(0).getAsJsonObject();

    assertEquals("LeftOut", out.get("id").getAsString(), "the name it goes by does not change");
    assertEquals("Right Out", out.get("label").getAsString());
    var start = out.getAsJsonArray("points").get(0).getAsJsonArray();
    assertEquals(-4.0, start.get(0).getAsDouble());
    assertEquals(-3.0, start.get(1).getAsDouble());
    assertEquals(-6.0, out.getAsJsonArray("markers").get(1).getAsJsonObject().get("x").getAsDouble());

    // Not mirrored, as the depot does not move.
    JsonObject depot = describe(AutoSide.RIGHT, Optional.of(Alliance.BLUE))
        .getAsJsonArray("paths").get(2).getAsJsonObject();
    assertEquals("Left", depot.get("onlySide").getAsString());
    assertEquals("[6.0,-1.0,1.57]", depot.getAsJsonArray("points").get(0).toString());
  }

  private JsonObject describe(AutoSide side, Optional<Alliance> alliance) {
    return JsonParser.parseString(AutoCatalogJson.write(
        m_catalog,
        List.of(new AutoPreset("There And Back", "LeftOut", "LeftBack")),
        List.of("wrong"),
        side,
        alliance,
        Seconds.of(20))).getAsJsonObject();
  }
}
