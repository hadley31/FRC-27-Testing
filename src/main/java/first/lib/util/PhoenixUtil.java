package first.lib.util;

import java.util.function.Supplier;

import org.wpilib.driverstation.DriverStationErrors;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.Slot0Configs;

import first.lib.mechanism.Gains;

/** Helpers for configuring CTRE devices. */
public final class PhoenixUtil {
  private static final int MAX_ATTEMPTS = 5;

  private PhoenixUtil() {
  }

  /** The gains held in a motor's slot. */
  public static Gains gainsOf(Slot0Configs slot) {
    return new Gains(slot.kS, slot.kV, slot.kA, slot.kG, slot.kP, slot.kI, slot.kD);
  }

  /**
   * Retries a config-apply call until it reports success or the attempt budget runs out.
   *
   * <p>Running out is reported to the driver station. A motor that missed its configuration still runs,
   * only without its current and travel limits, so it must not go unnoticed.
   */
  public static void tryUntilOk(Supplier<StatusCode> configCall) {
    StatusCode status = StatusCode.OK;
    for (int i = 0; i < MAX_ATTEMPTS; i++) {
      status = configCall.get();
      if (status.isOK()) {
        return;
      }
    }

    DriverStationErrors.reportError(
        "A CTRE device was not configured, and may be missing its limits: " + status, true);
  }
}
