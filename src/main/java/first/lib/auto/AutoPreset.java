package first.lib.auto;

import java.util.List;

/**
 * An auto that ships with the code, offered on the dashboard beside the favorites saved from it.
 *
 * @param steps written the way {@link AutoCatalog#parse} reads them
 */
public record AutoPreset(String name, List<String> steps) {
  public AutoPreset(String name, String... steps) {
    this(name, List.of(steps));
  }
}
