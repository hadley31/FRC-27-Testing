package first.lib.util;

import java.util.function.Supplier;

import org.wpilib.driverstation.DriverStationErrors;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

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
   * Opens a second motor on the same mechanism and has it copy whatever the first one does.
   *
   * <p>It is configured like the first except in two ways. It has no travel limits: a follower enforces
   * its limits against its own encoder, which nobody zeroes, so it would give up partway and leave the
   * first motor to carry the load alone. The first motor's limits stop them both. And it reads its own
   * rotor even if the first reads a CANcoder, because copying an output takes no sensor.
   *
   * @param port the second motor's CAN id, on the same bus as the first
   * @param alignment whether it is mounted the same way round as the first or facing it
   * @param leaderConfig what the first motor was told about the mechanism, which is left as it is
   * @return the second motor, for the caller to hold on to
   */
  public static TalonFX createFollower(
      TalonFX leader, int port, MotorAlignmentValue alignment, TalonFXConfiguration leaderConfig) {
    var follower = new TalonFX(port, leader.getNetwork());

    var feedback = leaderConfig.Feedback;
    var config = leaderConfig.clone()
        .withSoftwareLimitSwitch(new SoftwareLimitSwitchConfigs())
        .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(
            feedback.RotorToSensorRatio * feedback.SensorToMechanismRatio));
    tryUntilOk(() -> follower.getConfigurator().apply(config));
    tryUntilOk(() -> follower.setControl(new Follower(leader.getDeviceID(), alignment)));

    return follower;
  }

  /**
   * Configures a CANcoder and has a motor read it.
   *
   * <p>Everything is as the two configurations say, except in two ways. The CANcoder keeps the magnet
   * offset it already has, because that is where its zero lives; see {@link #zero}. And the motor's
   * feedback comes from this CANcoder, whatever its configuration says.
   *
   * @param motorConfig how the mechanism is geared and limited, which is left as it is
   * @param encoderConfig how the CANcoder is mounted, which is left as it is
   * @return what the motor was told in the end
   */
  public static TalonFXConfiguration configureFused(
      TalonFX motor,
      TalonFXConfiguration motorConfig,
      CANcoder encoder,
      CANcoderConfiguration encoderConfig) {
    var keepingZero = encoderConfig.clone();
    keepingZero.MagnetSensor.MagnetOffset = refreshedMagnetConfig(encoder).MagnetOffset;
    tryUntilOk(() -> encoder.getConfigurator().apply(keepingZero));

    var fused = motorConfig.clone();
    fused.Feedback
        .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
        .withFeedbackRemoteSensorID(encoder.getDeviceID());
    tryUntilOk(() -> motor.getConfigurator().apply(fused));

    return fused;
  }

  /**
   * Makes a CANcoder read {@code home} where it is now. Everything here is in the CANcoder's own
   * rotations.
   *
   * <p>In two steps, because it may be several rotations from where it was switched on. The magnet offset
   * can only take off the part within one rotation, so what is left is a whole number of them, and
   * setting the position clears those.
   *
   * @param reading what the CANcoder reads now
   * @return the offset that did it, for {@link #setZeroOffset} to put back later
   */
  public static double zero(CANcoder encoder, double reading, double home) {
    MagnetSensorConfigs magnet = refreshedMagnetConfig(encoder);
    magnet.MagnetOffset = withinOneRotation(magnet.MagnetOffset - reading + home);

    tryUntilOk(() -> encoder.getConfigurator().apply(magnet));
    tryUntilOk(() -> encoder.setPosition(home));

    // The sign flips because MagnetOffset is added to what the sensor reports, while the offset of a
    // ZeroableMechanismIO is taken away from it.
    return -magnet.MagnetOffset;
  }

  /**
   * Has a CANcoder take {@code offset} off what it reads.
   *
   * @param offset in the CANcoder's own rotations. Whole ones are ignored, since they mean nothing to a
   *     sensor that only knows its place within one
   */
  public static void setZeroOffset(CANcoder encoder, double offset) {
    MagnetSensorConfigs magnet = refreshedMagnetConfig(encoder);
    magnet.MagnetOffset = withinOneRotation(-offset);

    tryUntilOk(() -> encoder.getConfigurator().apply(magnet));
  }

  /**
   * The CANcoder's magnet configuration as the device currently holds it.
   *
   * <p>Read back rather than kept, so the sensor stays the one place the zero lives -- and so the
   * direction and discontinuity point it was configured with survive an offset being written here.
   */
  private static MagnetSensorConfigs refreshedMagnetConfig(CANcoder encoder) {
    var magnet = new MagnetSensorConfigs();
    tryUntilOk(() -> encoder.getConfigurator().refresh(magnet));
    return magnet;
  }

  /** The same place on the magnet, at most half a rotation either way. */
  private static double withinOneRotation(double rotations) {
    return rotations - Math.rint(rotations);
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
