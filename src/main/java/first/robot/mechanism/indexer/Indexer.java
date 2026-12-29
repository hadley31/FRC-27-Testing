package first.robot.mechanism.indexer;

import first.lib.mechanism.angularvelocity.AngularVelocityMechanism;
import first.lib.mechanism.angularvelocity.AngularVelocityMechanismIO;

/** What moves fuel along the hopper to the {@code Feeder}, which lifts it into the shooter. */
public class Indexer extends AngularVelocityMechanism<AngularVelocityMechanismIO> {
  public Indexer(AngularVelocityMechanismIO io) {
    super(io);
  }
}
