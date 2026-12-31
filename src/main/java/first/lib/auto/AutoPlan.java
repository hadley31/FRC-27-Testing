package first.lib.auto;

import java.util.List;
import java.util.Optional;

import org.wpilib.units.measure.Time;

/**
 * A whole auto, as the steps that make it up. {@link AutoCatalog#parse} is what makes one, so the steps
 * are known to fit together.
 */
public record AutoPlan(List<Step> steps) {
  /** One step of an auto. */
  public sealed interface Step {
    /**
     * Drives a path, doing what its markers ask for along the way.
     *
     * @param timeLimit how long to wait for each awaited action on it, in place of the action's own limit
     */
    record Drive(AutoPath path, Optional<Time> timeLimit) implements Step {
    }

    /** Does one thing without driving. */
    record Perform(AutoAction action, Time timeLimit) implements Step {
    }
  }

  /** The first path in the auto, which is where the robot has to be placed. */
  public Optional<AutoPath> firstPath() {
    return steps.stream()
        .filter(Step.Drive.class::isInstance)
        .map(step -> ((Step.Drive) step).path())
        .findFirst();
  }

  /** The same auto on the other side of the field. Paths that meet still meet once both are mirrored. */
  public AutoPlan mirrored() {
    return new AutoPlan(steps.stream()
        .<Step>map(step -> switch (step) {
          case Step.Drive drive -> new Step.Drive(drive.path().mirrored(), drive.timeLimit());
          case Step.Perform perform -> perform;
        })
        .toList());
  }
}
