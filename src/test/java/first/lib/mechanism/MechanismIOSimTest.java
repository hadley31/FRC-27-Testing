package first.lib.mechanism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SystemcoreSim;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;

import first.lib.mechanism.angle.AngleMechanismIO;
import first.lib.mechanism.angle.AngleMechanismInputsAutoLogged;
import first.lib.mechanism.angle.TalonFXAngleMechanismIO;
import first.lib.mechanism.angle.TalonFXFusedCANcoderAngleMechanismIO;
import first.lib.mechanism.angularvelocity.AngularVelocityMechanismIO;
import first.lib.mechanism.angularvelocity.AngularVelocityMechanismInputsAutoLogged;
import first.lib.mechanism.angularvelocity.TalonFXAngularVelocityMechanismIO;
import first.lib.mechanism.position.PositionMechanismIO;
import first.lib.mechanism.position.PositionMechanismInputsAutoLogged;
import first.lib.mechanism.position.TalonFXFusedCANcoderPositionMechanismIO;
import first.lib.mechanism.position.TalonFXPositionMechanismIO;
import first.lib.mechanism.sim.ArmModel;
import first.lib.mechanism.sim.ElevatorModel;
import first.lib.mechanism.sim.FlywheelModel;
import first.lib.mechanism.sim.MechanismModel;

/** Covers what a simulated mechanism does with what its motors are told, through the IO a robot would use. */
class MechanismIOSimTest {
  private static final CANBus kBus = new CANBus("physics");

  @BeforeAll
  static void initHal() {
    HAL.initialize();
  }

  @BeforeEach
  void enable() {
    setEnabled(true);
  }

  @AfterEach
  void disable() {
    setEnabled(false);
    SystemcoreSim.setVInVoltage(12);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  // MARK: - Whichever way it is wired

  @Test
  void aWheelGetsUpToSpeedWhicheverWayItsMotorsFace() {
    int id = 1;
    for (var inverted : InvertedValue.values()) {
      for (var alignment : MotorAlignmentValue.values()) {
        var config = wheel();
        config.MotorOutput.withInverted(inverted);
        var io = new TalonFXAngularVelocityMechanismIO(id, kBus, config)
            .withFollower(id + 1, alignment)
            .withSimModel(new FlywheelModel(DCMotor.getKrakenX60Foc(2), 1, KilogramSquareMeters.of(0.0005)));
        id += 2;

        for (double target : new double[] {40, -40}) {
          assertHolds(target, io);
        }
      }
    }
  }

  @Test
  void aCANcoderTurnsWithItsMechanismWhicheverWayItCounts() {
    int id = 11;
    for (var inverted : InvertedValue.values()) {
      for (var direction : SensorDirectionValue.values()) {
        var encoderConfig = new CANcoderConfiguration();
        encoderConfig.MagnetSensor.withSensorDirection(direction).withMagnetOffset(0.3);
        var config = arm();
        config.Feedback.withRotorToSensorRatio(12).withSensorToMechanismRatio(3);
        config.MotorOutput.withInverted(inverted);
        var io = new TalonFXFusedCANcoderAngleMechanismIO(id, id + 1, kBus, config, encoderConfig)
            .withSimModel(armModel(0.1, 20));
        id += 2;

        String which = inverted + " and " + direction;
        runUntil(which + " to start where it is", io::halt, () -> Math.abs(degreesOf(io) - 20) < 0.5);
        assertGetsTo(60, io, which);
        assertGetsTo(5, io, which);
      }
    }
  }

  // MARK: - Whatever it is asked for

  /** The motor's current is worked out from a speed that is a loop old, which must not set it shaking. */
  @Test
  void aVoltageTurnsAMechanismSteadilyAndHaltingStopsIt() {
    var weightless = arm();
    weightless.Slot0.withKG(0);
    var io = new TalonFXAngleMechanismIO(21, kBus, weightless).withSimModel(armModel(0.001, 10));
    io.zero(Degrees.of(10));
    double degreesPerSecond = Math.toDegrees(0.5 * DCMotor.getKrakenX60Foc(1).Kv / 36);

    runUntil("it to get going", () -> io.setVoltage(Volts.of(0.5)), () -> degreesOf(io) > 15);
    for (int i = 0; i < 20; i++) {
      step(() -> io.setVoltage(Volts.of(0.5)));
      assertEquals(degreesPerSecond, degreesPerSecondOf(io), 1);
    }

    for (int i = 0; i < 5; i++) {
      step(io::halt);
      degreesOf(io);
    }
    double stopped = degreesOf(io);
    for (int i = 0; i < 10; i++) {
      step(io::halt);
      assertEquals(stopped, degreesOf(io), 0.1);
    }
  }

  @Test
  void aMechanismStopsAtTheEndOfItsTravelHoweverFastItIsGoing() {
    var io = new TalonFXAngleMechanismIO(23, kBus, arm()).withSimModel(armModel(0.001, 10));
    io.zero(Degrees.of(10));
    for (int i = 0; i < 50; i++) {
      step(() -> io.setVoltage(Volts.of(12)));
      double degrees = degreesOf(io);
      assertTrue(degrees < 90.1, "went to " + degrees);
    }
    assertEquals(90, degreesOf(io), 0.1);
  }

  /** The wheel drags as much as the code says it does, so any other feedforward gets its speed wrong. */
  @Test
  void aWheelHoldsItsSpeedOnlyOnTheRightFeedforward() {
    var config = wheel();
    config.Slot0.withKS(20).withKV(0.2);
    var io = new TalonFXAngularVelocityMechanismIO(22, kBus, config)
        .withSimModel(new FlywheelModel(DCMotor.getKrakenX60Foc(1), 1, KilogramSquareMeters.of(0.002)));

    assertHolds(40, io);

    // As tuning does. Too much feedforward pushes it past, until kP is holding back as much.
    io.setGains(new Gains(30, 0.5, 0, 0, 5, 0, 0));
    double tooFast = (30 - 20 + 0.5 * 60 + 5 * 60) / (5 + 0.2);
    assertSettles("the wheel", tooFast, 1,
        () -> io.setTargetAngularVelocity(RotationsPerSecond.of(60)), () -> speedOf(io));
  }

  @Test
  void aWheelCanOnlyGoAsFastAsTheBatteryLetsIt() {
    var motor = DCMotor.getKrakenX60Foc(1);
    var io = new TalonFXAngularVelocityMechanismIO(26, kBus, wheel())
        .withSimModel(new FlywheelModel(motor, 1, KilogramSquareMeters.of(0.002)));
    assertHolds(80, io);

    SystemcoreSim.setVInVoltage(6);
    assertSettles("the wheel", 6 * motor.Kv / (2 * Math.PI), 1,
        () -> io.setTargetAngularVelocity(RotationsPerSecond.of(80)), () -> speedOf(io));

    SystemcoreSim.setVInVoltage(12);
    assertHolds(80, io);
  }

  @Test
  void anArmFallsOnceNothingHoldsItUp() {
    var io = new TalonFXAngleMechanismIO(24, kBus, arm()).withSimModel(armModel(0.1, 10));
    io.zero(Degrees.of(10));

    assertGetsTo(45, io, "the arm");
    runUntil("it to fall", io::halt, () -> degreesOf(io) < 0.5);
  }

  /** Friction only holds it back, so it must not set it creeping or shaking either. */
  @Test
  void frictionHoldsAMechanismStill() {
    var config = arm();
    config.Slot0.withKS(10);
    var io = new TalonFXAngleMechanismIO(25, kBus, config).withSimModel(armModel(0.001, 45));
    io.zero(Degrees.of(45));
    for (int i = 0; i < 50; i++) {
      step(io::halt);
      assertEquals(45, degreesOf(io), 0.1);
    }
  }

  // MARK: - Whichever kind it is

  @Test
  void anElevatorGoesWhereItIsSentAndNoFurtherThanItsStops() {
    var travelPerRotation = Meters.of(0.12);
    var bare = new TalonFXPositionMechanismIO(31, kBus, travelPerRotation, elevator())
        .withSimModel(elevatorModel());
    bare.zero(Meters.of(0.02));

    var fusedConfig = elevator();
    fusedConfig.Feedback.withRotorToSensorRatio(5).withSensorToMechanismRatio(2);
    fusedConfig.MotorOutput.withInverted(InvertedValue.Clockwise_Positive);
    var fused = new TalonFXFusedCANcoderPositionMechanismIO(
        32, 33, kBus, travelPerRotation, fusedConfig, new CANcoderConfiguration())
        .withSimModel(elevatorModel());

    for (PositionMechanismIO io : List.of(bare, fused)) {
      String which = io.getClass().getSimpleName();
      runUntil(which + " to start where it is", io::halt, () -> Math.abs(metersOf(io) - 0.02) < 0.005);
      for (double target : new double[] {0.9, 0.1}) {
        assertSettles(
            which, target, 0.01, () -> io.setTargetPosition(Meters.of(target)), () -> metersOf(io));
      }

      for (int i = 0; i < 75; i++) {
        step(() -> io.setVoltage(Volts.of(12)));
        double meters = metersOf(io);
        assertTrue(meters < 1.001, which + " went to " + meters);
      }
      assertEquals(1, metersOf(io), 0.001);
    }
  }

  // MARK: - What is simulated

  private static TalonFXConfiguration wheel() {
    var config = new TalonFXConfiguration();
    config.Slot0.withKP(5);
    return config;
  }

  /** From level to straight up. */
  private static TalonFXConfiguration arm() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.withNeutralMode(NeutralModeValue.Brake);
    config.Feedback.withSensorToMechanismRatio(36);
    config.Slot0.withKG(8).withKP(800).withKD(60).withGravityType(GravityTypeValue.Arm_Cosine);
    config.TorqueCurrent.withPeakForwardTorqueCurrent(60).withPeakReverseTorqueCurrent(-60);
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(Degrees.of(0)).withReverseSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(Degrees.of(90)).withForwardSoftLimitEnable(true);
    return config;
  }

  private static MechanismModel armModel(double inertia, double startingDegrees) {
    return new ArmModel(
        DCMotor.getKrakenX60Foc(1),
        36,
        KilogramSquareMeters.of(inertia),
        Degrees.of(0),
        Degrees.of(90),
        Degrees.of(startingDegrees));
  }

  /** With one metre of travel. */
  private static TalonFXConfiguration elevator() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.withNeutralMode(NeutralModeValue.Brake);
    config.Feedback.withSensorToMechanismRatio(10);
    config.Slot0.withKG(12).withKP(150).withKD(15);
    config.TorqueCurrent.withPeakForwardTorqueCurrent(80).withPeakReverseTorqueCurrent(-80);
    config.SoftwareLimitSwitch
        .withReverseSoftLimitThreshold(0).withReverseSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(1 / 0.12).withForwardSoftLimitEnable(true);
    return config;
  }

  private static MechanismModel elevatorModel() {
    return new ElevatorModel(
        DCMotor.getKrakenX60Foc(1),
        10,
        Meters.of(0.12),
        Kilograms.of(20),
        Meters.zero(),
        Meters.of(1),
        Meters.of(0.02));
  }

  // MARK: - Running it

  private static double metersOf(PositionMechanismIO io) {
    var inputs = new PositionMechanismInputsAutoLogged();
    io.updateInputs(inputs);
    return inputs.currentPosition.in(Meters);
  }

  private static double speedOf(AngularVelocityMechanismIO io) {
    var inputs = new AngularVelocityMechanismInputsAutoLogged();
    io.updateInputs(inputs);
    return inputs.currentAngularVelocity.in(RotationsPerSecond);
  }

  private static double degreesPerSecondOf(AngleMechanismIO io) {
    var inputs = new AngleMechanismInputsAutoLogged();
    io.updateInputs(inputs);
    return inputs.currentAngularVelocity.in(DegreesPerSecond);
  }

  private static double degreesOf(AngleMechanismIO io) {
    var inputs = new AngleMechanismInputsAutoLogged();
    io.updateInputs(inputs);
    return inputs.currentAngle.in(Degrees);
  }

  private static void assertGetsTo(double degrees, AngleMechanismIO io, String what) {
    assertSettles(what, degrees, 1, () -> io.setTargetAngle(Degrees.of(degrees)), () -> degreesOf(io));
  }

  private static void assertHolds(double rotationsPerSecond, AngularVelocityMechanismIO io) {
    assertSettles("the wheel", rotationsPerSecond, 0.5,
        () -> io.setTargetAngularVelocity(RotationsPerSecond.of(rotationsPerSecond)), () -> speedOf(io));
  }

  /** And stays there, rather than only passing by. */
  private static void assertSettles(
      String what, double target, double tolerance, Runnable request, DoubleSupplier measured) {
    int[] steps = {0};
    runUntil("%s to settle at %s".formatted(what, target), request, () -> {
      steps[0] = Math.abs(measured.getAsDouble() - target) < tolerance ? steps[0] + 1 : 0;
      return steps[0] >= 10;
    });
  }

  /** Keeps asking for the same thing until the mechanism has done it, or has had five seconds to. */
  private static void runUntil(String what, Runnable request, BooleanSupplier done) {
    for (int i = 0; i < 250; i++) {
      step(request);
      if (done.getAsBoolean()) {
        return;
      }
    }
    throw new AssertionError("Gave up waiting for " + what);
  }

  private static void step(Runnable request) {
    Unmanaged.feedEnable(100);
    request.run();
    try {
      Thread.sleep(20);
    } catch (InterruptedException interrupted) {
      throw new IllegalStateException(interrupted);
    }
  }
}
