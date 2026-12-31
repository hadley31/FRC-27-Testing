package first.lib.tuning;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.stream.Collectors;

import org.wpilib.backend.NetworkTablesTunableBackend;
import org.wpilib.framework.RobotBase;
import org.wpilib.networktables.MultiSubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.NetworkTableInstance.NetworkMode;
import org.wpilib.networktables.Topic;
import org.wpilib.tunable.TunableRegistry;
import org.wpilib.units.Measure;

import com.google.gson.Gson;

/**
 * What {@code RobotBase} sets up for tunables, for a test that has no robot: a NetworkTables server
 * and the framework's backend on it.
 *
 * <p>On a robot AdvantageKit swaps in a backend of its own that also logs. Both publish the same
 * topics and apply edits the same way; {@link #update()} stands in for the start of a loop.
 */
public final class TunableServer implements AutoCloseable {
  private static final Gson kGson = new Gson();

  private final NetworkTableInstance m_inst = NetworkTableInstance.getDefault();
  private final Path m_saveFile;

  /** RobotBase has one of these too: without it, saved values never reach local readers. */
  private final MultiSubscriber m_everything = new MultiSubscriber(m_inst, new String[] {""});

  /** How the framework publishes a measure. */
  @SuppressWarnings("rawtypes")
  private final TunableRegistry.TypeHandler<Measure> m_measureHandler;

  /** Starts a server with nothing saved on it. */
  public TunableServer() {
    try {
      m_saveFile = Files.createTempFile("tunables", ".json");
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }

    startServer("[]");
    m_measureHandler = robotMeasureHandler();
    wipe();
  }

  /**
   * The handler a robot program registers for measures. It is private to {@link RobotBase}, so the
   * only way to test against the real one is to construct a robot and take it.
   *
   * <p>Needs the server to be running already, so that the robot does not start one of its own on the
   * project's {@code networktables.json}.
   */
  @SuppressWarnings("rawtypes")
  private static TunableRegistry.TypeHandler<Measure> robotMeasureHandler() {
    try (var robot = new RobotBase() {
      @Override
      public void startCompetition() {
      }

      @Override
      public void endCompetition() {
      }
    }) {
      return TunableRegistry.getTypeHandler(Measure.class);
    }
  }

  /** Forgets everything, saved values included. Call before each test. */
  public void wipe() {
    stop();
    start("[]");
  }

  /**
   * Restarts the robot: every declaration is gone, and what comes back is exactly what was flagged
   * for saving.
   *
   * <p>The save file is written here rather than left to the old server. That one saves on its own
   * thread, and stopping it can beat the last edit there.
   */
  public void reboot() {
    String saved = Arrays.stream(m_inst.getTopics())
        .filter(topic -> topic.exists() && topic.isPersistent())
        .map(this::savedForm)
        .collect(Collectors.joining(",\n", "[", "]"));

    stop();
    start(saved);
  }

  /**
   * Runs a loop as far as tunables are concerned: applies whatever dashboards have edited, publishes
   * whatever the robot has, and refreshes {@link TrackedTunables}.
   */
  public void update() {
    TunableRegistry.update();
    TrackedTunables.refresh();
  }

  /** Edits a number the way a dashboard does, and runs a loop. */
  public void edit(String path, double value) {
    try (var publisher = m_inst.getDoubleTopic(path).publish()) {
      publisher.set(value);
      update();
    }
  }

  /** Presses or releases a command's button the way a dashboard does, and runs a loop. */
  public void press(String commandPath, boolean running) {
    try (var publisher = m_inst.getBooleanTopic(commandPath + "/running").publish()) {
      publisher.set(running);
      update();
    }
  }

  /** Whether a command's button shows as pressed on a dashboard. */
  public boolean isPressed(String commandPath) {
    update();
    try (var subscriber = m_inst.getBooleanTopic(commandPath + "/running").subscribe(false)) {
      return subscriber.get();
    }
  }

  /** Edits an array the way a dashboard does, without running a loop. */
  public void send(String path, double[] value) {
    try (var publisher = m_inst.getDoubleArrayTopic(path).publish()) {
      publisher.set(value);
    }
  }

  /** Edits a list of text the way a dashboard does, and runs a loop. */
  public void edit(String path, String[] value) {
    try (var publisher = m_inst.getStringArrayTopic(path).publish()) {
      publisher.set(value);
      update();
    }
  }

  /** Edits text the way a dashboard does, and runs a loop. */
  public void edit(String path, String value) {
    try (var publisher = m_inst.getStringTopic(path).publish()) {
      publisher.set(value);
      update();
    }
  }

  @Override
  public void close() {
    stop();
    m_everything.close();

    try {
      Files.deleteIfExists(m_saveFile);
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  private void start(String saved) {
    startServer(saved);
    TunableRegistry.registerTypeHandler(Measure.class, m_measureHandler);
    TunableRegistry.registerBackend("", new NetworkTablesTunableBackend(m_inst, "/Tunables"));
  }

  private void startServer(String saved) {
    try {
      Files.writeString(m_saveFile, saved);
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }

    // Port 0 lets the system choose, so test classes can run side by side.
    m_inst.startServer(m_saveFile.toString(), "", "", 0);

    // As RobotBase does. Saved values are readable from here on.
    while (m_inst.getNetworkMode().contains(NetworkMode.STARTING)) {
      Thread.onSpinWait();
    }
  }

  private void stop() {
    TunableRegistry.reset();
    TrackedTunables.reset();
    m_inst.stopServer();
  }

  /** One entry of the server's {@code networktables.json}. */
  private String savedForm(Topic topic) {
    try (var subscriber = topic.genericSubscribe()) {
      String value = switch (topic.getTypeString()) {
        case "double" -> Double.toString(subscriber.getDouble(Double.NaN));
        case "double[]" -> Arrays.toString(subscriber.getDoubleArray(new double[0]));
        case "string" -> kGson.toJson(subscriber.getString(""));
        case "string[]" -> kGson.toJson(subscriber.getStringArray(new String[0]));
        default -> throw new IllegalStateException(
            topic.getName() + " is saved as a " + topic.getTypeString()
                + ", which this class cannot write yet");
      };

      return "{\"name\": \"%s\", \"type\": \"%s\", \"value\": %s, \"properties\": %s}"
          .formatted(topic.getName(), topic.getTypeString(), value, topic.getProperties());
    }
  }
}
