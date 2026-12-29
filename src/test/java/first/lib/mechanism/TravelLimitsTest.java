package first.lib.mechanism;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Inches;

import java.util.List;
import java.util.function.Consumer;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import first.lib.mechanism.angle.TalonFXAngleMechanismIO;
import first.lib.mechanism.angle.TalonFXFusedCANcoderAngleMechanismIO;
import first.lib.mechanism.position.TalonFXFusedCANcoderPositionMechanismIO;
import first.lib.mechanism.position.TalonFXPositionMechanismIO;

/** Pins that every TalonFX mechanism that goes to a place has to be told where its travel ends. */
class TravelLimitsTest {
  private static final CANBus kBus = new CANBus("sim");

  /** Each way of building one, from the motor's configuration. */
  private static final List<Consumer<TalonFXConfiguration>> kMechanisms = List.of(
      config -> new TalonFXAngleMechanismIO(60, kBus, config),
      config -> new TalonFXPositionMechanismIO(60, kBus, Inches.of(1), config),
      config -> new TalonFXFusedCANcoderAngleMechanismIO(60, 61, kBus, config),
      config -> new TalonFXFusedCANcoderAngleMechanismIO(
          60, 61, kBus, config, new CANcoderConfiguration()),
      config -> new TalonFXFusedCANcoderPositionMechanismIO(
          60, 61, kBus, Inches.of(1), config, new CANcoderConfiguration()));

  @BeforeAll
  static void initHal() {
    HAL.initialize();
  }

  private static TalonFXConfiguration limited(boolean reverse, boolean forward) {
    var config = new TalonFXConfiguration();
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(-1).withReverseSoftLimitEnable(reverse)
        .withForwardSoftLimitThreshold(1).withForwardSoftLimitEnable(forward);
    return config;
  }

  private static void assertRefused(TalonFXConfiguration config) {
    for (var build : kMechanisms) {
      var refusal = assertThrows(IllegalArgumentException.class, () -> build.accept(config));
      assertTrue(refusal.getMessage().contains("TalonFX 60"), refusal.getMessage());
    }
  }

  @Test
  void aMotorWithoutBothLimitsIsRefused() {
    assertRefused(new TalonFXConfiguration());
    // A threshold does nothing until it is enabled.
    assertRefused(limited(false, false));
    assertRefused(limited(true, false));
    assertRefused(limited(false, true));
  }

  @Test
  void aMotorWithBothIsNot() {
    for (var build : kMechanisms) {
      assertDoesNotThrow(() -> build.accept(limited(true, true)));
    }
  }

  @Test
  void neitherIsOneThatCanTurnForEver() {
    var config = new TalonFXConfiguration();
    config.ClosedLoopGeneral.withContinuousWrap(true);
    for (var build : kMechanisms) {
      assertDoesNotThrow(() -> build.accept(config));
    }
  }
}
