package first.robot.v2_Redundancy.subsystems.funnel;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.io.base.CANBusId;
import edu.wpi.team190.gompeilib.io.encoder.config.AbsoluteEncoderConfig;
import edu.wpi.team190.gompeilib.io.encoder.config.SensorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.motor.config.OpenLoopRamps;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.config.SoftLimits;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRollerConstants;
import java.util.Map;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

public class V2_RedundancyFunnelConstants {

  public static final ArmConstants CLAP_DADDY_CONSTANTS;
  public static final GenericRollerConstants ROLLER_CONSTANTS;

  public static final AbsoluteEncoderConfig CLAP_DADDY_ENCODER;

  public static final Map<ClapDaddyState, Setpoint<AngleUnit>> CLAP_DADDY_STATES;
  public static final Map<FunnelRollerState, Setpoint<VoltageUnit>> ROLLER_STATES;

  static {
    CLAP_DADDY_CONSTANTS =
        ArmConstants.builder()
            .withMotor(
                MotorConfig.builder()
                    .withCanId(41)
                    .withBus(CANBusId.port(CANPort.CAN_S0))
                    .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                    .withNeutralMode(NeutralMode.BRAKE)
                    .withCurrentLimits(new CurrentLimits(20, 40))
                    .withSoftLimits(SoftLimits.between(Degrees.of(0), Degrees.of(95)))
                    .withGearRatio(34.0)
                    .withEnableFOC(true)
                    .withSlot(
                        GainSlot.ZERO,
                        SlotConfig.position(
                            Gains.angularPosition(Volts)
                                .withPrefix("Funnel/Clap Daddy")
                                .withKP(VoltsPerRotation.ofNative(125))
                                .withKD(VoltsPerRotationPerSecond.ofNative(5))
                                .withKS(Volts.of(0.224))
                                .build()))
                    .build())
            .withArmParameters(
                ArmConstants.ArmParameters.builder()
                    .withArmGearbox(DCMotor.getKrakenX60Foc(1))
                    .withMinAngle(Degrees.of(0))
                    .withMaxAngle(Degrees.of(95))
                    .withPlant(
                        PlantCharacterization.ofInertia(
                                DCMotor.getKrakenX60Foc((1)), 34.0, KilogramSquareMeters.of(0.0042))
                            .build())
                    .build())
            .withConstraints(
                AngularPositionConstraints.builder()
                    .withPrefix("Funnel/Clap Daddy")
                    .withMaxVelocity(RotationsPerSecond.of(200.0))
                    .withMaxAcceleration(RotationsPerSecondPerSecond.of(200.0))
                    .withGoalTolerance(Degrees.of(1))
                    .build())
            .withCharacterization(
                CharacterizationConfig.voltage()
                    .withPrefix("Funnel/Clap Daddy/Characterization")
                    .withRampRate(VoltsPerSecond.ofNative(0.75))
                    .withStepOutput(Volts.of(4.5))
                    .withQuasistaticTimeout(Seconds.of(4))
                    .withDynamicTimeout(Seconds.of(4))
                    .withSettleTime(Seconds.of(1))
                    .build())
            .withPositionOffsetStep(Degrees.of(1))
            .withVoltageOffsetStep(Volts.of(0.5))
            .build();

    ROLLER_CONSTANTS =
        GenericRollerConstants.builder()
            .withMotor(
                MotorConfig.builder()
                    .withCanId(40)
                    .withBus(CANBusId.port(CANPort.CAN_S0))
                    .withDirection(MotorDirection.CLOCKWISE_POSITIVE)
                    .withNeutralMode(NeutralMode.BRAKE)
                    .withCurrentLimits(
                        CurrentLimits.builder()
                            .withSupplyCurrentLimit(Amps.of(20.0))
                            .withStatorCurrentLimit(Amps.of(40.0))
                            .build())
                    .withGearRatio(16.0 / 3)
                    .withOpenLoopRamps(
                        new OpenLoopRamps(Seconds.of(0.0), Seconds.of(0.25), Seconds.of(0.0)))
                    .withEnableFOC(true)
                    .build())
            .withRollerGearbox(DCMotor.getKrakenX60Foc(1))
            .withPlant(
                PlantCharacterization.ofInertia(
                        DCMotor.getKrakenX60Foc(1), 16.0 / 3, KilogramSquareMeters.of(0.0042))
                    .build())
            .withVoltageOffsetStep(Volts.of(1))
            .build();

    CLAP_DADDY_ENCODER =
        AbsoluteEncoderConfig.builder()
            .withCanId(40)
            .withBus(CANBusId.port(CANPort.CAN_S0))
            .withDirection(SensorDirection.CLOCKWISE_POSITIVE)
            .withMagnetOffset(Degrees.of(90))
            .build();

    CLAP_DADDY_STATES =
        Map.of(
            ClapDaddyState.OPENED, angle(Degrees.of(60)),
            ClapDaddyState.CLOSED, angle(Degrees.of(93)),
            ClapDaddyState.CLIMB, angle(Degrees.of(0)));

    ROLLER_STATES =
        Map.of(
            FunnelRollerState.STOP, voltage(Volts.of(0.0)),
            FunnelRollerState.INTAKE, voltage(Volts.of(12.0)),
            FunnelRollerState.EXTAKE, voltage(Volts.of(-12.0)));
  }

  private static Setpoint<AngleUnit> angle(Angle angle) {
    return new Setpoint<>(
        angle, CLAP_DADDY_CONSTANTS.positionOffsetStep, Degrees.of(0), Degrees.of(95));
  }

  private static Setpoint<VoltageUnit> voltage(Voltage voltage) {
    return new Setpoint<>(
        voltage, ROLLER_CONSTANTS.voltageOffsetStep, Volts.of(-12.0), Volts.of(12.0));
  }

  public enum ClapDaddyState {
    OPENED,
    CLOSED,
    CLIMB
  }

  public enum FunnelRollerState {
    STOP,
    INTAKE,
    EXTAKE
  }
}
