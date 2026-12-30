package first.lib.util;

import java.util.function.DoubleFunction;
import java.util.function.Supplier;

import org.wpilib.driverstation.DriverStationErrors;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.lib.mechanism.Gains;

/** Helpers for configuring CTRE devices. */
public final class PhoenixUtil {
  private static final int MAX_ATTEMPTS = 5;

  /** How many steps a CANcoder's {@code MagnetOffset} has to a rotation. */
  private static final double MAGNET_OFFSET_STEPS = 4096.0;

  private PhoenixUtil() {
  }

  /** The gains held in a motor's slot. */
  public static Gains gainsOf(Slot0Configs slot) {
    return new Gains(slot.kS, slot.kV, slot.kA, slot.kG, slot.kP, slot.kI, slot.kD);
  }

  /**
   * Refuses a motor that would not stop at either end of its mechanism's travel, by throwing.
   *
   * <p>Limits left out by mistake do not show until something is sent too far, so this says so as soon
   * as the code starts, on the robot or in simulation. A mechanism that can turn for ever has none to
   * give, and is configured with {@code ContinuousWrap} instead.
   */
  public static void requireTravelLimits(int motorId, TalonFXConfiguration config) {
    var limits = config.SoftwareLimitSwitch;
    boolean limited = limits.ReverseSoftLimitEnable && limits.ForwardSoftLimitEnable;

    if (!limited && !config.ClosedLoopGeneral.ContinuousWrap) {
      throw new IllegalArgumentException((
          "TalonFX %d needs a soft limit at both ends of its travel. Set and enable them in the"
              + " SoftwareLimitSwitch part of its configuration, or turn on ContinuousWrap if its"
              + " mechanism can turn for ever.").formatted(motorId));
    }
  }

  /**
   * How to send a motor to a position, given in rotations of the output.
   *
   * <p>Along a Motion Magic profile if the motor was configured with one, and straight there if it was
   * not. The gains belong with that choice: ones tuned behind a profile only ever see a small error, and
   * would throw the mechanism across its whole travel if handed all of it at once.
   */
  public static DoubleFunction<ControlRequest> positionControl(TalonFXConfiguration config) {
    var profile = config.MotionMagic;
    if (profile.MotionMagicCruiseVelocity > 0 && profile.MotionMagicAcceleration > 0) {
      var profiled = new MotionMagicTorqueCurrentFOC(0);
      return profiled::withPosition;
    }

    var direct = new PositionTorqueCurrentFOC(0);
    return direct::withPosition;
  }

  /**
   * How to run a motor at a speed, given in rotations of the output per second.
   *
   * <p>If the motor was configured with a {@code MotionMagicAcceleration}, the speed asked of it gets there
   * at that rate. Otherwise it is asked for the whole change at once.
   */
  public static DoubleFunction<ControlRequest> velocityControl(TalonFXConfiguration config) {
    if (config.MotionMagic.MotionMagicAcceleration > 0) {
      var ramped = new MotionMagicVelocityTorqueCurrentFOC(0);
      return ramped::withVelocity;
    }

    var direct = new VelocityTorqueCurrentFOC(0);
    return direct::withVelocity;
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
   * Configures a CANcoder as asked, except that a magnet offset of zero means that the code does not know
   * it. The CANcoder then keeps the one it has, because that is where its zero lives; see {@link #zero}.
   *
   * @param config how the CANcoder is mounted, which is left as it is
   */
  public static void configureKeepingZero(CANcoder encoder, CANcoderConfiguration config) {
    var keepingZero = config.clone();
    keepingZero.MagnetSensor.MagnetOffset = toMagnetOffset(
        config.MagnetSensor.MagnetOffset != 0
            ? config.MagnetSensor.MagnetOffset
            : refreshedMagnetConfig(encoder).MagnetOffset);
    tryUntilOk(() -> encoder.getConfigurator().apply(keepingZero));
  }

  /**
   * Configures a motor to read a CANcoder. Everything else is as {@code config} says, which is left as it
   * is.
   *
   * @return what the motor was told in the end
   */
  public static TalonFXConfiguration configureFused(
      TalonFX motor, TalonFXConfiguration config, CANcoder encoder) {
    var fused = config.clone();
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
    magnet.MagnetOffset = toMagnetOffset(magnet.MagnetOffset - reading + home);

    tryUntilOk(() -> encoder.getConfigurator().apply(magnet));
    tryUntilOk(() -> encoder.setPosition(home));

    return zeroOffsetOf(magnet);
  }

  /** What a CANcoder is taking off what it reads, in its own rotations. */
  public static double getZeroOffset(CANcoder encoder) {
    return zeroOffsetOf(refreshedMagnetConfig(encoder));
  }

  /**
   * The sign flips because {@code MagnetOffset} is added to what the sensor reports, while the offset of
   * a {@code ZeroableMechanismIO} is taken away from it.
   */
  private static double zeroOffsetOf(MagnetSensorConfigs magnet) {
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
    magnet.MagnetOffset = toMagnetOffset(-offset);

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

  /**
   * The same place on the magnet, at most half a rotation either way, on the nearest step a CANcoder can
   * hold.
   *
   * <p>Phoenix drops whatever is past the last whole step, and for about half of them that includes the
   * step itself: writing back exactly what was read comes out one lower. A zero is written back at every
   * boot, so it would creep. A quarter of a step on top makes every one of them come out as it went in.
   */
  private static double toMagnetOffset(double rotations) {
    double steps = Math.rint((rotations - Math.rint(rotations)) * MAGNET_OFFSET_STEPS);
    return (steps + 0.25 * Math.signum(steps)) / MAGNET_OFFSET_STEPS;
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

  /** A simulated motor, turned so that forwards for its mechanism is forwards for what simulates that. */
  public static TalonFXSimState simStateOf(TalonFX motor, TalonFXConfiguration config) {
    var state = motor.getSimState();
    state.Orientation = orientation(config.MotorOutput.Inverted == InvertedValue.Clockwise_Positive);
    return state;
  }

  /** As for a motor, and with the zero the CANcoder has now taken to be right. */
  public static CANcoderSimState simStateOf(CANcoder encoder) {
    var magnet = refreshedMagnetConfig(encoder);
    var state = encoder.getSimState();
    state.Orientation = orientation(magnet.SensorDirection == SensorDirectionValue.Clockwise_Positive);
    state.SensorOffset = magnet.MagnetOffset;
    return state;
  }

  private static ChassisReference orientation(boolean clockwise) {
    return clockwise ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
  }
}
