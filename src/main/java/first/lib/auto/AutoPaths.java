package first.lib.auto;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.wpilib.system.Filesystem;

import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import com.google.gson.JsonParser;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;

/**
 * Reads the paths Choreo saved into the deploy directory.
 *
 * <p>A file is only read again once it has changed. An opmode is rebuilt every time it is selected, and
 * reading every path takes long enough to notice. In simulation a path that has just been redrawn is
 * therefore picked up by selecting the opmode again.
 */
public final class AutoPaths {
  private static final File kDirectory = new File(Filesystem.getDeployDirectory(), "choreo");
  private static final String kExtension = ".traj";

  /**
   * @param untimedMarkers how many markers were left out for having no time. A marker gets its time when
   *                       Choreo generates the path, so one added since then has none
   */
  record LoadedPath(AutoPath path, int untimedMarkers) {
  }

  private record CachedFile(long lastModified, LoadedPath loaded) {
  }

  private static final Map<String, CachedFile> s_cache = new HashMap<>();

  private AutoPaths() {
  }

  /** Every path there is, by name. One that cannot be read has no samples. */
  static List<LoadedPath> loadAll() {
    return Arrays.stream(Choreo.availableTrajectories()).sorted().map(AutoPaths::loadFile).toList();
  }

  /**
   * One path by name. If there is no such path, Choreo raises an alert and this has no samples.
   *
   * @param name the name it has in Choreo
   */
  public static AutoPath load(String name) {
    return loadFile(name).path();
  }

  private static LoadedPath loadFile(String name) {
    File file = new File(kDirectory, name + kExtension);
    CachedFile cached = s_cache.get(name);

    if (cached == null || cached.lastModified() != file.lastModified()) {
      Trajectory<SwerveSample> trajectory = Choreo.<SwerveSample>loadTrajectory(name)
          .orElseGet(() -> new Trajectory<SwerveSample>(name, List.of(), List.of(), List.of()));
      int untimedMarkers = countMarkers(file) - trajectory.events().size();

      cached = new CachedFile(
          file.lastModified(),
          new LoadedPath(new AutoPath(name, trajectory), Math.max(0, untimedMarkers)));
      s_cache.put(name, cached);
    }

    return cached.loaded();
  }

  /** Counts the markers in the file, as Choreo leaves out the ones it cannot use without a word. */
  private static int countMarkers(File file) {
    try {
      JsonObject saved = JsonParser.parseString(Files.readString(file.toPath())).getAsJsonObject();
      return saved.getAsJsonArray("events").size();
    } catch (IOException | JsonParseException | IllegalStateException | NullPointerException e) {
      // Whatever is wrong with the file, Choreo has already raised an alert about it.
      return 0;
    }
  }
}
