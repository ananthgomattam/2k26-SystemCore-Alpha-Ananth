package first.robot.v2_Redundancy.subsystems.manipulator;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.io.base.CANBusId;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.GravityType;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.motor.config.OpenLoopRamps;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.config.SoftLimits;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.common.homing.CurrentHoming;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRollerConstants;
import java.util.Map;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

public class V2_RedundancyManipulatorConstants {

  public static final ArmConstants ARM_CONSTANTS;
  public static final CurrentHoming.Config<AngleUnit> ARM_HOMING;

  public static final GenericRollerConstants ROLLER_CONSTANTS;

  public static final Map<ManipulatorArmState, Setpoint<AngleUnit>> ARM_STATES;
  public static final Map<ManipulatorRollerState, Setpoint<VoltageUnit>> ROLLER_STATES;

  static {
    ARM_CONSTANTS =
        ArmConstants.builder()
            .withMotor(
                MotorConfig.builder()
                    .withCanId(31)
                    .withBus(CANBusId.port(CANPort.CAN_S0))
                    .withDirection(MotorDirection.CLOCKWISE_POSITIVE)
                    .withNeutralMode(NeutralMode.BRAKE)
                    .withCurrentLimits(new CurrentLimits(40, 40))
                    .withSoftLimits(SoftLimits.between(Degrees.of(-77), Degrees.of(75)))
                    .withGearRatio(90.0)
                    .withEnableFOC(true)
                    .withSlot(
                        GainSlot.ZERO,
                        SlotConfig.position(
                            Gains.angularPosition(Volts)
                                .withPrefix("Manipulator/Arm/Slot0")
                                .withKP(VoltsPerRotation.ofNative(125))
                                .withKG(Volts.of(0.66177))
                                .withKS(Volts.of(0.24274))
                                .build()))
                    .withSlot(
                        GainSlot.ONE,
                        SlotConfig.position(
                            Gains.angularPosition(Volts)
                                .withPrefix("Manipulator/Arm/Slot1")
                                .withKP(VoltsPerRotation.ofNative(125))
                                .withKG(Volts.of(2.0762))
                                .withKS(Volts.of(0.65347))
                                .build()))
                    .build())
            .withArmParameters(
                ArmConstants.ArmParameters.builder()
                    .withArmGearbox(DCMotor.getKrakenX60Foc(1))
                    .withMinAngle(Degrees.of(-77))
                    .withMaxAngle(Degrees.of(75))
                    .withPlant(
                        PlantCharacterization.ofInertia(
                                DCMotor.getKrakenX60Foc((1)), 90.0, KilogramSquareMeters.of(0.004))
                            .withKG(Volts.of(0.66177))
                            .withGravityType(GravityType.COSINE)
                            .build())
                    .build())
            .withConstraints(
                AngularPositionConstraints.builder()
                    .withPrefix("Manipulator/Arm/Constraints")
                    .withMaxVelocity(RotationsPerSecond.of(5.0))
                    .withMaxAcceleration(RotationsPerSecondPerSecond.of(2.0))
                    .withGoalTolerance(Degrees.of(1.5))
                    .build())
            .withCharacterization(
                CharacterizationConfig.voltage()
                    .withPrefix("Manipulator/Arm/Characterization")
                    .withRampRate(VoltsPerSecond.ofNative(0.75))
                    .withStepOutput(Volts.of(4.5))
                    .withQuasistaticTimeout(Seconds.of(4))
                    .withDynamicTimeout(Seconds.of(4))
                    .withSettleTime(Seconds.of(1))
                    .build())
            .withPositionOffsetStep(Degrees.of(1))
            .withVoltageOffsetStep(Volts.of(0.5))
            .build();

    ARM_HOMING =
        new CurrentHoming.Config<>(
            CurrentHoming.Output.volts(Volts.of(-1.0)),
            Amps.of(-40.0),
            Amps.of(5.0),
            Degrees.of(-77));

    ROLLER_CONSTANTS =
        GenericRollerConstants.builder()
            .withMotor(
                MotorConfig.builder()
                    .withCanId(30)
                    .withBus(CANBusId.port(CANPort.CAN_S0))
                    .withDirection(MotorDirection.CLOCKWISE_POSITIVE)
                    .withNeutralMode(NeutralMode.COAST)
                    .withCurrentLimits(
                        CurrentLimits.builder()
                            .withSupplyCurrentLimit(Amps.of(40.0))
                            .withStatorCurrentLimit(Amps.of(40.0))
                            .build())
                    .withGearRatio(3.0)
                    .withOpenLoopRamps(
                        new OpenLoopRamps(Seconds.of(0.0), Seconds.of(0.25), Seconds.of(0.0)))
                    .withEnableFOC(true)
                    .build())
            .withRollerGearbox(DCMotor.getKrakenX60Foc(1))
            .withPlant(
                PlantCharacterization.ofInertia(
                        DCMotor.getKrakenX60Foc(1), 3.0, KilogramSquareMeters.of(0.004))
                    .build())
            .withVoltageOffsetStep(Volts.of(1))
            .build();

    ARM_STATES =
        Map.of(
            ManipulatorArmState.STOW_UP, angle(Degrees.of(75)),
            ManipulatorArmState.PROCESSOR, angle(Degrees.of(-61.279296875 + 20)),
            ManipulatorArmState.REEF_INTAKE, angle(Degrees.of(-61.279296875 + 15)),
            ManipulatorArmState.STOW_DOWN, angle(Degrees.of(-77)),
            ManipulatorArmState.FLOOR_INTAKE, angle(Degrees.of(-73.5)));

    ROLLER_STATES =
        Map.of(
            ManipulatorRollerState.STOP, voltage(Volts.of(0)),
            ManipulatorRollerState.CORAL_INTAKE, voltage(Volts.of(6)),
            ManipulatorRollerState.CORAL_SCORE, voltage(Volts.of(4.8 * 1.56)),
            ManipulatorRollerState.CORAL_L4, voltage(Volts.of(4.6 * 1.56)),
            ManipulatorRollerState.CORAL_L1, voltage(Volts.of(3.5 * 1.56)),
            ManipulatorRollerState.ALGAE_INTAKE, voltage(Volts.of(12)),
            ManipulatorRollerState.ALGAE_SCORE, voltage(Volts.of(-6)),
            ManipulatorRollerState.ALGAE_REMOVE, voltage(Volts.of(-12)));
  }

  private static Setpoint<AngleUnit> angle(Angle angle) {
    return new Setpoint<>(angle, ARM_CONSTANTS.positionOffsetStep, Degrees.of(-77), Degrees.of(75));
  }

  private static Setpoint<VoltageUnit> voltage(Voltage voltage) {
    return new Setpoint<>(
        voltage, ROLLER_CONSTANTS.voltageOffsetStep, Volts.of(-12.0), Volts.of(12.0));
  }

  public enum ManipulatorArmState {
    STOW_UP,
    PROCESSOR,
    REEF_INTAKE,
    STOW_DOWN,
    FLOOR_INTAKE,
    ZERO
  }

  public enum ManipulatorRollerState {
    STOP,
    CORAL_INTAKE,
    CORAL_SCORE,
    CORAL_L4,
    CORAL_L1,
    ALGAE_INTAKE,
    ALGAE_SCORE,
    ALGAE_REMOVE
  }
}
