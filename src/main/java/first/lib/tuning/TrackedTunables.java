package first.lib.tuning;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.SequencedMap;
import java.util.TreeMap;
import java.util.function.Function;
import java.util.function.Supplier;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableBase;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableConfig;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.TunableOption;
import org.wpilib.tunable.Tunables;
import org.wpilib.tunable.util.PathUtil;
import org.wpilib.units.Measure;
import org.wpilib.util.Alert;

/**
 * {@link Tunables}, plus the two things it does not do: save a value across a reboot, and say when
 * the robot is no longer running what the code says.
 *
 * <p>Everything here hands back an ordinary {@code org.wpilib.tunable} object, published under
 * {@code /Tunables} like any other. AdvantageKit applies dashboard edits before any user code runs
 * and logs each one, so a replay sees the same edit on the same loop. Reach for plain
 * {@link Tunables} when neither of the extras matters, a command button being the usual case.
 *
 * <h2>Units</h2>
 *
 * <p>WPILib publishes a measure in its base unit, whatever unit it was written in: an angle is in
 * radians and a speed of rotation in radians per second. It labels the topic with that unit, which is
 * what lets a dashboard convert it into the one a person wants to read and type.
 *
 * <h2>Persist a tuned value; do not persist a behaviour switch</h2>
 *
 * <p>A measured number -- a gain, an offset, a table -- is what persistence is for: a tuning session
 * should survive the restarts between matches. Use an {@code addPersistent} method.
 *
 * <p>Only a value that differs from the code is saved. Saving the rest would freeze the defaults of the
 * day the robot first ran: a gain nobody has tuned would come back as the zero it once was, and beat
 * the one since written in code.
 *
 * <p>A <em>behaviour</em> switch is the opposite. A persisted kill switch from a Thursday debug
 * session will quietly still be set at Saturday's event, so a switch resets to its code default at
 * every boot, and that default is the <em>competition</em> behaviour.
 *
 * <h2>The alerts</h2>
 *
 * <p>A saved value wins over the code default, which means the running robot can silently disagree
 * with the source. {@link #refresh()} raises an alert for each persistent value in that state, giving
 * the value and what the code says. They have a group of their own, {@link #kAlertGroup}, so that a
 * long tuning session does not bury the alerts about something being wrong. Values that reset at boot
 * are logged as off-default but do not alert: they cannot outlive the session that changed them, and a
 * driver who flips a switch on purpose should not be nagged.
 *
 * <p>Tuned values belong back in source. Treat the alerts as a to-do list, not a status line.
 *
 * <h2>Declare these from the {@code Robot} constructor or later</h2>
 *
 * <p>By then {@code RobotBase} has started the NetworkTables server and loaded the saved values, and
 * AdvantageKit is running. A persistent value declared earlier would find nothing saved and publish
 * the code default over what was.
 */
public final class TrackedTunables {
  /** The alert group holding one alert per persistent value, identified by the value's name. */
  public static final String kAlertGroup = "Tunables";

  /** Where the framework publishes tunables, which is where saved ones have to be read back from. */
  private static final String kNtRoot = "/Tunables";

  /** The log table holding what each persistent value was restored to at boot. */
  private static final String kRestoredLogKey = "RestoredTunables";

  /**
   * Published as an NT topic property, which is what the server goes by when it decides what to save
   * to {@code networktables.json}.
   */
  private static final TunableConfig kPersistent = TunableConfig.of(TunableOption.property("persistent", "true"));

  /**
   * Medium, not low: the whole point is to be noticed, and a blue "i" reads as "informational,
   * ignore". Not high either -- a tuned value is expected during a tuning session, and crying wolf
   * in the normal case costs you the next real high-priority alert.
   */
  private static final Alert.Level kAlertLevel = Alert.Level.MEDIUM;

  /** @param alert raised while the value is off default, or null for one that is not persistent */
  private record Declaration(Supplier<Object> value, Object codeDefault, Alert alert) {
    boolean persistent() {
      return alert != null;
    }

    boolean isDefault() {
      return Objects.equals(value.get(), codeDefault);
    }

    /** The value beside the one in code, under whichever name suits the reader. */
    String describeAs(String name) {
      return "%s = %s (code: %s)".formatted(name, describe(value.get()), describe(codeDefault));
    }
  }

  /** Every declared value by its full NT path, sorted. */
  private static final SequencedMap<String, Declaration> s_declared = new TreeMap<>();

  private TrackedTunables() {
  }

  /**
   * A switch that resets to its default every boot.
   *
   * @param name the name to publish under, e.g. {@code "Turret/AutoAim"}
   * @param codeDefault the competition behaviour
   */
  public static TunableBoolean addBoolean(String name, boolean codeDefault) {
    TunableBoolean tunable = TunableBoolean.create(codeDefault);
    declare(name, tunable, tunable::get, codeDefault, false);
    return tunable;
  }

  /**
   * A number that resets to its default every boot.
   *
   * @param name the name to publish under
   * @param codeDefault the value every boot starts from
   */
  public static TunableDouble addDouble(String name, double codeDefault) {
    TunableDouble tunable = TunableDouble.create(codeDefault);
    declare(name, tunable, tunable::get, codeDefault, false);
    return tunable;
  }

  /**
   * A number the robot saves and restores at boot.
   *
   * <p>For the genuinely dimensionless: gains, ratios, scale factors. A physical quantity wants
   * {@link #addPersistentMeasure}, which keeps the unit attached to it.
   *
   * @param name the name to publish under
   * @param codeDefault the value used until something is saved on the robot
   */
  public static TunableDouble addPersistentDouble(String name, double codeDefault) {
    TunableDouble tunable = TunableDouble.createConfig(restore(name, codeDefault), kPersistent);
    declare(name, tunable, tunable::get, codeDefault, true);
    return tunable;
  }

  /**
   * A physical quantity that resets to its default every boot.
   *
   * @param name the name to publish under
   * @param codeDefault the value committed in code
   */
  public static <M extends Measure<?>> Tunable<M> addMeasure(String name, M codeDefault) {
    Tunable<M> tunable = Tunable.create(codeDefault);
    declare(name, tunable, tunable::get, codeDefault, false);
    return tunable;
  }

  /**
   * A physical quantity the robot saves and restores at boot.
   *
   * @param name the name to publish under
   * @param codeDefault the value used until something is saved. What gets saved is always in the base
   *     unit, so changing the unit this is written in does not change what a saved number means
   */
  public static <M extends Measure<?>> Tunable<M> addPersistentMeasure(String name, M codeDefault) {
    // A unit gives back a measure of its own dimension, but is not declared precisely enough to say so.
    @SuppressWarnings("unchecked")
    M restored = (M) codeDefault.unit().ofBaseUnits(restore(name, codeDefault.baseUnitMagnitude()));
    Tunable<M> tunable = Tunable.createConfig(restored, kPersistent);
    declare(name, tunable, tunable::get, codeDefault, true);
    return tunable;
  }

  /**
   * An array of numbers of any length, optionally saved and restored at boot.
   *
   * <p>Not tracked, unlike everything else here. An array is one part of something larger, a table
   * column say, so whatever owns it is what can say whether the whole still matches the code. See
   * {@code TunableShotProfile}.
   *
   * <p>The same goes for {@link #setSaved}: a persistent array is saved until its owner says it need
   * not be.
   *
   * @param name the name to publish under
   * @param codeDefault the value used until something is saved
   * @param persistent whether the robot saves the value across a reboot
   * @param onTune called after a dashboard edit has been applied, along with every other edit that
   *     arrived in the same loop
   */
  public static Tunable<double[]> addDoubleArray(
      String name, double[] codeDefault, boolean persistent, Runnable onTune) {
    if (!persistent) {
      Tunable<double[]> tunable = Tunable.createConfig(
          codeDefault.clone(), TunableConfig.of(TunableOption.onTune(onTune)));
      publish(name, tunable);
      return tunable;
    }

    double[] restored = restore(
        name,
        codeDefault.clone(),
        path -> {
          try (var saved = NetworkTableInstance.getDefault().getDoubleArrayTopic(path).subscribe(codeDefault)) {
            return saved.get();
          }
        },
        LogTable::put,
        LogTable::get);
    Tunable<double[]> tunable = Tunable.createConfig(restored, kPersistent.withOnTune(onTune));
    publish(name, tunable);
    return tunable;
  }

  /**
   * A list of text that the robot saves and restores at boot. Not tracked, like the other arrays.
   *
   * @param name the name to publish under
   * @param codeDefault the value used until something is saved
   * @param onTune called after a dashboard edit has been applied
   */
  public static Tunable<String[]> addPersistentStringArray(
      String name, String[] codeDefault, Runnable onTune) {
    String[] restored = restore(
        name,
        codeDefault.clone(),
        path -> {
          try (var saved = NetworkTableInstance.getDefault().getStringArrayTopic(path).subscribe(codeDefault)) {
            return saved.get();
          }
        },
        LogTable::put,
        LogTable::get);
    Tunable<String[]> tunable = Tunable.createConfig(restored, kPersistent.withOnTune(onTune));
    publish(name, tunable);
    return tunable;
  }

  /**
   * Text that the robot saves and restores at boot.
   *
   * <p>Not tracked. Text is something somebody picked rather than something somebody tuned, so there is
   * nothing to put back into the code.
   *
   * @param name the name to publish under
   * @param codeDefault the value used until something is saved
   */
  public static Tunable<String> addPersistentString(String name, String codeDefault) {
    String restored = restore(
        name,
        codeDefault,
        path -> {
          try (var saved = NetworkTableInstance.getDefault().getStringTopic(path).subscribe(codeDefault)) {
            return saved.get();
          }
        },
        LogTable::put,
        LogTable::get);
    Tunable<String> tunable = Tunable.createConfig(restored, kPersistent);
    publish(name, tunable);
    return tunable;
  }

  /**
   * Says whether the server should go on saving a persistent value. Everything but an array is looked
   * after by {@link #refresh()}.
   *
   * @param name the name the value was declared under
   * @param saved false once it matches the code, so that a new default in code can take over
   */
  public static void setSaved(String name, boolean saved) {
    setPathSaved(ntPath(name), saved);
  }

  private static void setPathSaved(String path, boolean saved) {
    if (Logger.hasReplaySource()) {
      return;
    }

    var topic = NetworkTableInstance.getDefault().getTopic(path);
    if (topic.isPersistent() != saved) {
      topic.setPersistent(saved);
    }
  }

  /**
   * Updates the alerts, the logged outputs, and which values are being saved. Call once per loop from
   * {@code Robot}.
   */
  public static void refresh() {
    List<String> nonDefault = new ArrayList<>();
    int nonDefaultPersistentCount = 0;

    for (var entry : s_declared.entrySet()) {
      String path = entry.getKey();
      Declaration declaration = entry.getValue();
      boolean differs = !declaration.isDefault();

      if (differs) {
        nonDefault.add(declaration.describeAs(path));
      }

      if (declaration.persistent()) {
        setPathSaved(path, differs);

        if (differs) {
          nonDefaultPersistentCount++;
          declaration.alert().setText(declaration.describeAs(shortName(path)));
        }

        declaration.alert().set(differs);
      }
    }

    Logger.recordOutput("Tuning/NonDefaultTunables", nonDefault.toArray(String[]::new));
    Logger.recordOutput("Tuning/NonDefaultTunableCount", nonDefault.size());
    Logger.recordOutput("Tuning/NonDefaultPersistentTunableCount", nonDefaultPersistentCount);
    // A saved topic stays in networktables.json after its declaration is deleted from source. This
    // is what lets a dashboard, or a person, tell the live ones from the leftovers.
    Logger.recordOutput(
        "Tuning/DeclaredTunablePaths", s_declared.sequencedKeySet().toArray(String[]::new));
    Logger.recordOutput("Tuning/TunablesPersisting", isPersisting());
  }

  /**
   * Forgets every declared value.
   *
   * <p>For tests, which build the same mechanism over and over and would otherwise be claiming its
   * names again each time. On a robot everything is constructed once, so a duplicate there is a bug.
   */
  public static void reset() {
    // An alert's name stays taken until it is closed, so the next declaration would throw.
    s_declared.values().stream()
        .filter(Declaration::persistent)
        .forEach(declaration -> declaration.alert().close());
    s_declared.clear();
  }

  /** Whether NetworkTables is running, and so whether anything declared will actually be saved. */
  private static boolean isPersisting() {
    var mode = NetworkTableInstance.getDefault().getNetworkMode();
    return mode.contains(NetworkTableInstance.NetworkMode.SERVER)
        || mode.contains(NetworkTableInstance.NetworkMode.CLIENT)
        || mode.contains(NetworkTableInstance.NetworkMode.STARTING);
  }

  /**
   * Records a value and publishes it.
   *
   * <p>The framework only warns about a duplicate and leaves the second one unpublished. That would
   * be two mechanisms where a dashboard edits the gains of one and the other quietly ignores it, so
   * here it throws.
   */
  private static void declare(
      String name,
      TunableBase tunable,
      Supplier<Object> value,
      Object codeDefault,
      boolean persistent) {
    String path = ntPath(name);

    if (s_declared.containsKey(path)) {
      throw new IllegalArgumentException("Duplicate tunable: '" + path + "'");
    }

    Alert alert = persistent ? new Alert(kAlertGroup, shortName(path), "", kAlertLevel) : null;
    var declaration = new Declaration(value, codeDefault, alert);
    s_declared.put(path, declaration);

    publish(name, tunable);

    if (persistent) {
      setPathSaved(path, !declaration.isDefault());
    }
  }

  /**
   * Publishes a value and makes sure its topic properties took: that it is to be saved, and what unit
   * it is in.
   *
   * <p>The server takes properties only from whoever publishes a topic first, and that can be a
   * dashboard, reconnecting while the robot is still booting. The value would then work all day and
   * silently never be saved, so the properties are set again on the topic itself.
   */
  private static void publish(String name, TunableBase tunable) {
    Tunables.publish(name, tunable);

    TunableConfig config = tunable.getConfig();
    if (config != null && !Logger.hasReplaySource()) {
      NetworkTableInstance.getDefault().getTopic(ntPath(name)).setProperties(config.getProperties());
    }
  }

  private static double restore(String name, double codeDefault) {
    return restore(
        name,
        codeDefault,
        path -> {
          try (var saved = NetworkTableInstance.getDefault().getDoubleTopic(path).subscribe(codeDefault)) {
            return saved.get();
          }
        },
        LogTable::put,
        LogTable::get);
  }

  /**
   * What a persistent value should start at: the saved value if there is one, or during replay,
   * whatever the robot that wrote the log started at.
   *
   * <p>This has to run before the value is published, since publishing writes the starting value over
   * whatever the topic held. Logged as an input because AdvantageKit records only edits made while
   * the robot is running, and a value saved last night is by definition not in the source a replay
   * would otherwise take it from.
   */
  private static <T> T restore(
      String name,
      T codeDefault,
      Function<String, T> readSaved,
      LogWriter<T> toLog,
      LogReader<T> fromLog) {
    var restored = new LoggableInputs() {
      private final String m_key = PathUtil.normalizeChildName(name);
      private T m_value = codeDefault;

      @Override
      public void toLog(LogTable table) {
        toLog.put(table, m_key, m_value);
      }

      @Override
      public void fromLog(LogTable table) {
        m_value = fromLog.get(table, m_key, codeDefault);
      }
    };

    if (!Logger.hasReplaySource()) {
      restored.m_value = readSaved.apply(ntPath(name));
    }

    Logger.processInputs(kRestoredLogKey, restored);
    return restored.m_value;
  }

  @FunctionalInterface
  private interface LogWriter<T> {
    void put(LogTable table, String key, T value);
  }

  @FunctionalInterface
  private interface LogReader<T> {
    T get(LogTable table, String key, T defaultValue);
  }

  private static String ntPath(String name) {
    return kNtRoot + PathUtil.normalizeName(name);
  }

  /** The name a value was declared under, from its full NT path. */
  private static String shortName(String path) {
    return path.substring(kNtRoot.length() + 1);
  }

  /** A value for a person to read: a measure in the unit the code gave it, anything else as it is. */
  private static String describe(Object value) {
    return value instanceof Measure<?> measure
        ? "%.4g %s".formatted(measure.magnitude(), measure.unit().symbol())
        : String.valueOf(value);
  }
}
