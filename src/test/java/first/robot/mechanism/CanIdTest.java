package first.robot.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;

import org.junit.jupiter.api.Test;

import first.robot.mechanism.drive.TunerConstants;

/**
 * Two motors with one id both obey whichever command arrived last, and nothing reports it. The hood
 * once shared an id with a swerve module that way.
 */
class CanIdTest {
  @Test
  void noTwoDevicesShareAnId() throws IllegalAccessException {
    List<Integer> ids = new ArrayList<>();
    for (var module : List.of(TunerConstants.kFrontLeft, TunerConstants.kFrontRight,
        TunerConstants.kBackLeft, TunerConstants.kBackRight)) {
      ids.add(module.DriveMotorId);
      ids.add(module.SteerMotorId);
      ids.add(module.EncoderId);
    }

    // Found by name, so a mechanism added later is checked without anyone remembering to list it.
    for (var field : MechanismConstants.class.getFields()) {
      if (field.getName().endsWith("Id")) {
        ids.add(field.getInt(null));
      }
    }

    ids.add(TunerConstants.kPigeonId);

    assertEquals(24, ids.size(), "the devices on the robot: " + ids);
    assertEquals(ids.size(), new HashSet<>(ids).size(), "repeated id in " + ids);
  }
}
