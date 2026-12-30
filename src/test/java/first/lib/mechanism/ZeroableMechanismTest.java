package first.lib.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

import first.lib.mechanism.angle.AngleMechanism;
import first.lib.mechanism.angle.AngleMechanismIO;
import first.lib.mechanism.angle.AngleMechanismInputsAutoLogged;
import first.lib.tuning.TunableServer;

/**
 * Covers what has to hold for a zero pressed on the dashboard to be worth anything: the mechanism
 * reads zero afterwards, the number is still there after a reboot, and the raw sensor reading stays
 * inside the IO where nothing above can act on it by mistake.
 */
class ZeroableMechanismTest {
  /**
   * An IO over an imaginary absolute sensor, applying the offset in software.
   */
  private static final class FakeAngleIO implements AngleMechanismIO {
    private Angle m_raw = Degrees.of(0);
    private Angle m_commandedRaw = Degrees.of(0);
    private Angle m_offset = Degrees.of(0);
    private final Angle m_configuredOffset;

    FakeAngleIO() {
      this(Degrees.of(0));
    }

    FakeAngleIO(Angle configuredOffset) {
      m_configuredOffset = configuredOffset;
    }

    @Override
    public void updateInputs(AngleMechanismInputsAutoLogged inputs) {
      inputs.currentAngle = m_raw.minus(m_offset);
    }

    @Override
    public void setTargetAngle(Angle angle) {
      m_commandedRaw = angle.plus(m_offset);
    }

    @Override
    public Angle zero(Angle home) {
      m_offset = m_raw.minus(home);
      return m_offset;
    }

    @Override
    public Angle getConfiguredZeroOffset() {
      return m_configuredOffset;
    }

    @Override
    public void setZeroOffset(Angle offset) {
      m_offset = offset;
    }

    @Override
    public Gains getConfiguredGains() {
      return Gains.kZero;
    }

    @Override
    public void setGains(Gains gains) {
    }

    @Override
    public void setVoltage(Voltage voltage) {
    }

    @Override
    public void setCurrent(Current current) {
    }

    @Override
    public void halt() {
    }
  }

  /** Named for its paths: {@code getName()} on a mechanism is its class's simple name. */
  private static final class Arm extends AngleMechanism<FakeAngleIO> {
    Arm() {
      super(new FakeAngleIO());
    }

    /** What {@code LoggedComponent.update()} does, without asking the logger for a real log. */
    void readInputs() {
      getIO().updateInputs(getInputs());
    }
  }

  private static final class OtherArm extends AngleMechanism<FakeAngleIO> {
    OtherArm() {
      super(new FakeAngleIO());
    }
  }

  /** Travels between 10 and 30 degrees, so it can never be put at zero. */
  private static final class ShortArm extends AngleMechanism<FakeAngleIO> {
    ShortArm() {
      super(new FakeAngleIO());
    }

    @Override
    protected Angle getHomeMeasurement() {
      return Degrees.of(10);
    }

    void readInputs() {
      getIO().updateInputs(getInputs());
    }
  }

  /** One whose zero was measured and written into the code. */
  private static final class MeasuredArm extends AngleMechanism<FakeAngleIO> {
    MeasuredArm() {
      super(new FakeAngleIO(Degrees.of(-17.5)));
    }

    void readInputs() {
      getIO().updateInputs(getInputs());
    }
  }

  private static TunableServer s_server;

  @BeforeAll
  static void startServer() {
    s_server = new TunableServer();
  }

  @AfterAll
  static void stopServer() {
    s_server.close();
  }

  @BeforeEach
  void startFresh() {
    s_server.wipe();
  }

  private static String offsetTopic(String name) {
    return "/Tunables/" + name + "/ZeroOffset";
  }

  @Test
  void zeroingTakesWhereverTheMechanismIsAsItsZero() {
    var arm = new Arm();
    arm.getIO().m_raw = Degrees.of(30);
    arm.readInputs();

    assertEquals(30.0, arm.getCurrentMeasurement().in(Degrees), 1e-9);

    arm.zero();
    arm.readInputs();

    assertEquals(0.0, arm.getCurrentMeasurement().in(Degrees), 1e-9);
  }

  @Test
  void aSecondZeroDoesNotWaitForTheStoredOffsetToRefresh() {
    var arm = new Arm();
    arm.getIO().m_raw = Degrees.of(30);
    arm.readInputs();
    arm.zero();

    // Moved 10 degrees further along the raw sensor, which now reads 10 in the zeroed frame.
    arm.getIO().m_raw = Degrees.of(40);
    arm.readInputs();
    assertEquals(10.0, arm.getCurrentMeasurement().in(Degrees), 1e-9);

    // Deliberately without refreshing the stored value in between. Working the new offset out from
    // the stored one plus the reported position would read a number that is a loop stale and land on
    // 10 rather than 40, which is why the IO takes the raw reading instead.
    arm.zero();
    arm.readInputs();

    assertEquals(0.0, arm.getCurrentMeasurement().in(Degrees), 1e-9);
    assertEquals(40.0, arm.getIO().m_offset.in(Degrees), 1e-9);
  }

  @Test
  void theOffsetIsStoredWhereADashboardCanReadAndTypeIt() {
    var arm = new Arm();
    arm.getIO().m_raw = Degrees.of(12.5);
    arm.readInputs();
    arm.zero();
    s_server.update();

    // Labelled with its unit, so a dashboard can offer degrees without having to guess.
    var topic = NetworkTableInstance.getDefault().getDoubleTopic(offsetTopic("Arm"));
    assertEquals(12.5, Radians.of(topic.subscribe(0.0).get()).in(Degrees), 1e-9);
    assertEquals("\"rad\"", topic.getProperty("unit"));

    // And persistent, which is the whole reason it is a stored value rather than a field.
    assertTrue(topic.isPersistent());
  }

  @Test
  void aZeroIsStillThereAfterAReboot() {
    var before = new Arm();
    before.getIO().m_raw = Degrees.of(7.5);
    before.readInputs();
    before.zero();
    s_server.update();

    // What a reboot looks like: the mechanism is new, the stored offset is not. The constructor is
    // what has to carry it across, since nothing else would.
    s_server.reboot();
    var arm = new Arm();
    arm.getIO().m_raw = Degrees.of(7.5);
    arm.readInputs();

    assertEquals(7.5, arm.getIO().m_offset.in(Degrees), 1e-9);
    assertEquals(0.0, arm.getCurrentMeasurement().in(Degrees), 1e-9);
  }

  @Test
  void aMechanismThatCannotReachZeroIsZeroedAtItsHome() {
    var before = new ShortArm();
    before.getIO().m_raw = Degrees.of(45);
    before.readInputs();
    before.zero();
    before.readInputs();

    assertEquals(10.0, before.getCurrentMeasurement().in(Degrees), 1e-9);
    // The offset is still where zero is, not where home is, so that it means the same for everything.
    assertEquals(35.0, before.getZeroOffset().get().in(Degrees), 1e-9);

    s_server.update();
    s_server.reboot();
    var arm = new ShortArm();
    arm.getIO().m_raw = Degrees.of(55);
    arm.readInputs();
    assertEquals(20.0, arm.getCurrentMeasurement().in(Degrees), 1e-9);
  }

  @Test
  void theZeroInTheCodeIsUsedUntilTheMechanismIsZeroed() {
    var before = new MeasuredArm();
    assertEquals(-17.5, before.getIO().m_offset.in(Degrees), 1e-9);
    s_server.update();
    // Not saved, or a different one deployed later would be ignored.
    var topic = NetworkTableInstance.getDefault().getDoubleTopic(offsetTopic("MeasuredArm"));
    assertFalse(topic.isPersistent());

    before.getIO().m_raw = Degrees.of(3);
    before.readInputs();
    before.zero();
    s_server.update();
    s_server.reboot();

    assertEquals(3.0, new MeasuredArm().getIO().m_offset.in(Degrees), 1e-9);
  }

  @Test
  void aMechanismIsNotOnTargetUntilItHasBeenGivenOne() {
    var arm = new Arm();
    arm.readInputs();
    assertEquals(0.0, arm.getCurrentMeasurement().in(Degrees), 1e-9);
    assertTrue(arm.getTarget().isEmpty());
    assertFalse(arm.isNearTarget());

    arm.setTarget(Degrees.of(0));
    assertTrue(arm.isNearTarget());
    arm.setTarget(Degrees.of(20));
    assertFalse(arm.isNearTarget());
  }

  @Test
  void aTargetIsGivenInTheZeroedFrameAndCommandedInRawTerms() {
    var arm = new Arm();
    arm.getIO().m_raw = Degrees.of(30);
    arm.readInputs();
    arm.zero();

    arm.setTarget(Degrees.of(10));

    // The caller said 10 and gets 10 back; the 40 the hardware was actually given never surfaces.
    assertEquals(10.0, arm.getTarget().orElseThrow().in(Degrees), 1e-9);
    assertEquals(40.0, arm.getIO().m_commandedRaw.in(Degrees), 1e-9);
  }

  @Test
  void theZeroButtonIsPublishedUnderTheMechanismsName() {
    new Arm();
    s_server.update();

    var inst = NetworkTableInstance.getDefault();
    String path = "/Tunables/Commands/Arm/Zero";

    // The "Command" type string is what makes a dashboard draw a button rather than a checkbox.
    assertEquals("Command", inst.getStringTopic(path + "/.type").subscribe("").get());
    assertEquals("Zero Arm", inst.getStringTopic(path + "/name").subscribe("").get());
  }

  @Test
  void theZeroButtonWorksWhileTheRobotIsDisabled() {
    assertTrue(HAL.initialize(), "HAL failed to initialize");
    assertTrue(RobotState.isDisabled(), "this test needs a disabled robot");
    var arm = new Arm();
    arm.getIO().m_raw = Degrees.of(30);
    String button = "/Tunables/Commands/Arm/Zero";

    s_server.press(button, true);
    Scheduler.getDefault().run();

    assertEquals(30.0, arm.getZeroOffset().get().in(Degrees), 1e-9);
    assertFalse(s_server.isPressed(button), "the button should release itself once zeroed");
  }

  @Test
  void twoMechanismsEachGetTheirOwnOffset() {
    var arm = new Arm();
    var otherArm = new OtherArm();
    arm.getIO().m_raw = Degrees.of(20);
    arm.readInputs();
    arm.zero();
    s_server.update();

    // Named after the mechanism rather than shared: two mechanisms quietly sharing one zero is a bug
    // you find on the field.
    assertEquals(20.0, arm.getZeroOffset().get().in(Degrees), 1e-9);
    assertEquals(0.0, otherArm.getZeroOffset().get().in(Degrees), 1e-9);
  }
}
