package first.lib.auto;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.ArrayList;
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
import first.lib.util.ChoreoCoordinates;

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
          .map(ChoreoCoordinates::fromBlueCorner)
          .orElseGet(() -> new Trajectory<SwerveSample>(name, List.of(), List.of(), List.of()));

      // From the file, as a path that cannot be mirrored must not be just because it has to be generated
      // again.
      List<String> markers = new ArrayList<>(readMarkers(file));
      boolean isMirrorable = !markers.removeAll(List.of(AutoPath.kNoMirrorMarker));
      AutoPath path = new AutoPath(name, trajectory, isMirrorable);

      cached = new CachedFile(
          file.lastModified(),
          new LoadedPath(path, Math.max(0, markers.size() - path.markers().size())));
      s_cache.put(name, cached);
    }

    return cached.loaded();
  }

  /** The names of the markers in the file. Choreo leaves out the ones without a time, and does not say so. */
  static List<String> readMarkers(File file) {
    try {
      JsonObject saved = JsonParser.parseString(Files.readString(file.toPath())).getAsJsonObject();
      return saved.getAsJsonArray("events").asList().stream()
          .map(marker -> marker.getAsJsonObject().get("name").getAsString())
          .toList();
    } catch (IOException | JsonParseException | IllegalStateException | NullPointerException e) {
      // Whatever is wrong with the file, Choreo has already raised an alert about it.
      return List.of();
    }
  }
}
