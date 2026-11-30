package first.robot.v2_Redundancy.subsystems.elevator;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;
import static org.wpilib.units.Units.VoltsPerMeterPerSecond;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.LinearConstraints;
import edu.wpi.team190.gompeilib.io.base.CANBusId;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.FollowerMotor;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.MotorAlignment;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.common.homing.CurrentHoming;
import edu.wpi.team190.gompeilib.robot.mechanisms.extension.ExtensionConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.extension.ExtensionConstants.ExtensionParameters;
import java.util.Map;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.measure.Distance;

public class V2_RedundancyElevatorConstants {

  public static final ExtensionConstants ELEVATOR_CONSTANTS;

  private static final Distance DRUM_RADIUS;
  private static final double METERS_PER_ROTOR_ROTATION;

  public static final double MAX_EXTENSION;
  public static final double MIN_EXTENSION;

  public static final CurrentHoming.Config<DistanceUnit> ELEVATOR_HOMING;

  public static final Map<ElevatorState, Setpoint<DistanceUnit>> ELEVATOR_POSITIONS;

  static {
    DRUM_RADIUS = Inches.of(2.256 / 2.0);

    METERS_PER_ROTOR_ROTATION = 2.0 * Math.PI * DRUM_RADIUS.in(Meters) / 4.0;

    MAX_EXTENSION = Meters.of(1.43).in(Meters) + (Inches.of(0.5)).in(Meters);
    MIN_EXTENSION = 0.0;

    ELEVATOR_CONSTANTS =
        ExtensionConstants.builder()
            .withMotor(
                MotorConfig.builder()
                    .withBus(CANBusId.port(CANPort.CAN_S0))
                    .withCanId(20)
                    .withFollower(new FollowerMotor(21, MotorAlignment.OPPOSED))
                    .withNeutralMode(NeutralMode.BRAKE)
                    .withGearRatio(4.0)
                    .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                    .withCurrentLimits(
                        CurrentLimits.builder()
                            .withSupplyCurrentLimit(Amps.of(40))
                            .withStatorCurrentLimit(Amps.of(80))
                            .build())
                    .withEnableFOC(true)
                    .build())
            .withDistancePerRadian(DRUM_RADIUS)
            .withSlot(
                GainSlot.ZERO,
                Gains.linearPosition(Volts)
                    .withPrefix("Elevator/Slot0")
                    .withKP(VoltsPerMeter.ofNative(1.0 / METERS_PER_ROTOR_ROTATION))
                    .withKS(Volts.of(0.225))
                    .withKV(VoltsPerMeterPerSecond.ofNative(0))
                    .withKG(Volts.of(0.075))
                    .build())
            .withSlot(
                GainSlot.ONE,
                Gains.linearPosition(Volts)
                    .withPrefix("Elevator/Slot1")
                    .withKP(VoltsPerMeter.ofNative(2.0 / METERS_PER_ROTOR_ROTATION))
                    .withKS(Volts.of(0.225))
                    .withKD(VoltsPerMeterPerSecond.ofNative(0.1 / METERS_PER_ROTOR_ROTATION))
                    .withKG(Volts.of(0.075))
                    .build())
            .withVoltageOffsetStep(Volts.of(1))
            .withHeightOffsetStep(Meters.of(0.01))
            .withExtensionParameters(
                ExtensionParameters.builder()
                    .withCarriageGearbox(DCMotor.getKrakenX60Foc(2))
                    .withMinLength(Meters.of(MIN_EXTENSION))
                    .withMaxLength(Meters.of(MAX_EXTENSION))
                    .withPlant(
                        PlantCharacterization.ofElevator(
                                DCMotor.getKrakenX60Foc(2),
                                4.0,
                                Kilograms.of(6.803886),
                                DRUM_RADIUS)
                            .build())
                    .build())
            .withConstraints(
                LinearConstraints.builder()
                    .withPrefix("Elevator/Constraints")
                    .withGoalTolerance(Meters.of(0.02))
                    .withMaxAcceleration(MetersPerSecondPerSecond.of(1))
                    .withMaxVelocity(MetersPerSecond.of(1))
                    .build())
            .withCharacterization(
                CharacterizationConfig.voltage()
                    .withPrefix("Elevator/Characterization")
                    .withRampRate(VoltsPerSecond.ofNative(1))
                    .withStepOutput(Volts.of(3))
                    .withQuasistaticTimeout(Seconds.of(3))
                    .withDynamicTimeout(Seconds.of(3))
                    .withSettleTime(Seconds.of(1))
                    .build())
            .build();

    ELEVATOR_HOMING =
        new CurrentHoming.Config<>(
            CurrentHoming.Output.volts(Volts.of(-1.0)),
            Amps.of(-40.0),
            Amps.of(5.0),
            Meters.of(MIN_EXTENSION));

    ELEVATOR_POSITIONS =
        Map.ofEntries(
            Map.entry(ElevatorState.STOW, height(Meters.of(0.0))),
            Map.entry(ElevatorState.CORAL_INTAKE, height(Meters.of(0.0))),
            Map.entry(ElevatorState.L1, height(Meters.of(0.11295250319916351))),
            Map.entry(ElevatorState.L2, height(Meters.of(0.37296301250898894))),
            Map.entry(ElevatorState.L3, height(Meters.of(0.7606347556550676).plus(Inches.of(1)))),
            Map.entry(ElevatorState.L4, height(Meters.of(1.3864590139769697).plus(Inches.of(0.5)))),
            Map.entry(
                ElevatorState.L4_PLUS, height(Meters.of(1.3864590139769697).plus(Inches.of(2)))),
            Map.entry(
                ElevatorState.ALGAE_FLOOR_INTAKE,
                height(Meters.of(0.2161583093038944).plus(Inches.of(1)))),
            Map.entry(
                ElevatorState.ALGAE_INTAKE_BOTTOM, height(Meters.of(0.79).minus(Inches.of(8)))),
            Map.entry(ElevatorState.ALGAE_INTAKE_TOP, height(Meters.of(1.17).minus(Inches.of(8)))),
            Map.entry(ElevatorState.ALGAE_MID, height(Meters.of(0.7073684509805078))),
            Map.entry(
                ElevatorState.ALGAE_SCORE,
                height(Meters.of(1.3864590139769697).plus(Inches.of(0.5)))),
            Map.entry(ElevatorState.POST_PROCESSOR, height(Meters.of(0.5))));
  }

  private static Setpoint<DistanceUnit> height(Distance height) {
    return new Setpoint<>(
        height,
        ELEVATOR_CONSTANTS.heightOffsetStep,
        Meters.of(MIN_EXTENSION),
        Meters.of(MAX_EXTENSION));
  }

  public enum ElevatorState {
    STOW,
    CORAL_INTAKE,
    L1,
    L2,
    L3,
    L4,
    L4_PLUS,
    ALGAE_FLOOR_INTAKE,
    ALGAE_INTAKE_BOTTOM,
    ALGAE_INTAKE_TOP,
    ALGAE_MID,
    ALGAE_SCORE,
    POST_PROCESSOR,
    HOMING
  }
}
