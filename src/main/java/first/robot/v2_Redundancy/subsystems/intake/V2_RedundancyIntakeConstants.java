package first.robot.v2_Redundancy.subsystems.intake;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.*;

import java.util.Map;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.LinearConstraints;
import edu.wpi.team190.gompeilib.io.base.CANBusId;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.motor.config.OpenLoopRamps;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.common.homing.CurrentHoming;
import edu.wpi.team190.gompeilib.robot.mechanisms.extension.ExtensionConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.extension.ExtensionConstants.ExtensionParameters;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRollerConstants;

public class V2_RedundancyIntakeConstants {

    public static final ExtensionConstants EXTENSION_CONSTANTS;
    public static final GenericRollerConstants ROLLER_CONSTANTS;

    public static final double MAX_EXTENSION;
    public static final double MIN_EXTENSION;

    public static final Distance EXTENSION_DRUM_RADIUS;

    public static final CurrentHoming.Config<DistanceUnit> EXTENSION_HOMING;

    public static final Map<IntakeExtensionState, Setpoint<DistanceUnit>> EXTENSION_STATES;
    public static final Map<IntakeRollerState, Setpoint<VoltageUnit>> ROLLER_STATES;


    static {

        MAX_EXTENSION = 0.3496120605;
        MIN_EXTENSION = 0;

        EXTENSION_DRUM_RADIUS = Inches.of(0.5);

        EXTENSION_CONSTANTS = ExtensionConstants.builder()
                .withMotor(
                        MotorConfig.builder()
                                .withCanId(60)
                                .withBus(CANBusId.port(CANPort.CAN_S0))
                                .withDirection(MotorDirection.CLOCKWISE_POSITIVE)
                                .withNeutralMode(NeutralMode.BRAKE)
                                .withCurrentLimits(
                                        CurrentLimits.builder()
                                                .withSupplyCurrentLimit(Amps.of(40.0))
                                                .withStatorCurrentLimit(Amps.of(40.0))
                                                .build())
                                .withGearRatio(3.0)
                                .withEnableFOC(true)
                                .build())
                .withSlot(
                        GainSlot.ZERO,
                        Gains.linearPosition(Volts)
                                .withPrefix("Intake/Extension/Slot0")
                                .withKP(VoltsPerMeter
                                        .ofNative(100.0 / (2 * Math.PI * EXTENSION_DRUM_RADIUS.in(Meters))))
                                .withKS(Volts.of(0.5))
                                .build())
                .withDistancePerRadian(EXTENSION_DRUM_RADIUS)
                .withVoltageOffsetStep(Volts.of(1))
                .withHeightOffsetStep(Meters.of(0.01))
                .withExtensionParameters(
                        ExtensionParameters.builder()
                                .withCarriageGearbox(DCMotor.getKrakenX60Foc(1))
                                .withMaxLength(Meters.of(MAX_EXTENSION))
                                .withMinLength(Meters.of(MIN_EXTENSION))
                                // The extension is horizontal, so gravity doesn't load it
                                .withPlant(
                                        PlantCharacterization.ofElevator(
                                                DCMotor.getKrakenX60Foc(1),
                                                3.0,
                                                Kilograms.of(2),
                                                EXTENSION_DRUM_RADIUS)
                                                .withKG(Volts.of(0))
                                                .build())
                                .build())
                .withConstraints(
                        LinearConstraints.builder()
                                .withPrefix("Intake/Extension/Constraints")
                                .withGoalTolerance(Meters.of(0.01))
                                .withMaxAcceleration(MetersPerSecondPerSecond.of(10))
                                .withMaxVelocity(MetersPerSecond.of(20))
                                .build())
                .withCharacterization(
                        CharacterizationConfig.voltage()
                                .withPrefix("Intake/Extension/Characterization")
                                .withRampRate(VoltsPerSecond.ofNative(1))
                                .withStepOutput(Volts.of(3))
                                .withQuasistaticTimeout(Seconds.of(3))
                                .withDynamicTimeout(Seconds.of(3))
                                .withSettleTime(Seconds.of(1))
                                .build())
                .build();

        EXTENSION_HOMING = new CurrentHoming.Config<>(
                CurrentHoming.Output.volts(Volts.of(-1.0)), Amps.of(-40.0), Amps.of(5.0), Meters.of(MIN_EXTENSION));

        EXTENSION_STATES = Map.of(
                IntakeExtensionState.STOW, height(Meters.of(0.0)),
                IntakeExtensionState.INTAKE, height(Meters.of(MAX_EXTENSION)),
                IntakeExtensionState.L1_EXT, height(Meters.of(0.0689).minus(Inches.of(0.5))));


        ROLLER_CONSTANTS = GenericRollerConstants.builder()
        .withMotor(
                MotorConfig.builder()
                    .withCanId(61)
                    .withBus(CANBusId.port(CANPort.CAN_S0))
                    .withDirection(MotorDirection.CLOCKWISE_POSITIVE)
                    .withNeutralMode(NeutralMode.COAST)
                    .withCurrentLimits(
                        CurrentLimits.builder()
                            .withSupplyCurrentLimit(Amps.of(40.0))
                            .withStatorCurrentLimit(Amps.of(40.0))
                            .build())
                    .withGearRatio(2.5)
                    .withOpenLoopRamps(
                        new OpenLoopRamps(Seconds.of(0.0), Seconds.of(0.25), Seconds.of(0.0)))
                    .withEnableFOC(true)
                    .build())
            .withRollerGearbox(DCMotor.getKrakenX60Foc(1))
            .withPlant(
                PlantCharacterization.ofInertia(
                        DCMotor.getKrakenX60Foc(1),
                        2.5,
                        KilogramSquareMeters.of(0.0042))
                    .build())
            .withVoltageOffsetStep(Volts.of(1))
            .build();

        ROLLER_STATES = Map.of(
            IntakeRollerState.STOP, voltage(Volts.of(0)),
            IntakeRollerState.INTAKE, voltage(Volts.of(6)),
            IntakeRollerState.EXTAKE, voltage(Volts.of(-6)),
            IntakeRollerState.RETRACT, voltage(Volts.of(-2))


        );
    }



    private static Setpoint<DistanceUnit> height(Distance height) {
        return new Setpoint<>(
                height,
                EXTENSION_CONSTANTS.heightOffsetStep,
                Meters.of(MIN_EXTENSION),
                Meters.of(MAX_EXTENSION));
    }

    private static Setpoint<VoltageUnit> voltage(Voltage voltage) {
    return new Setpoint<>(
        voltage, ROLLER_CONSTANTS.voltageOffsetStep, Volts.of(-12.0), Volts.of(12.0));
  }

    public enum IntakeExtensionState {
        STOW,
        INTAKE,
        L1_EXT,
        ZERO
    }

    public enum IntakeRollerState {
        STOP,
        INTAKE,
        RETRACT,
        EXTAKE
    }

}
