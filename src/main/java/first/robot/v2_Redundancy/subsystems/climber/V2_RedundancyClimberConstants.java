package first.robot.v2_Redundancy.subsystems.climber;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.motor.config.OpenLoopRamps;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRollerConstants;
import first.robot.v2_Redundancy.V2_RedundancyConstants;
import java.util.Map;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

public class V2_RedundancyClimberConstants {

  public static final GenericRollerConstants CLIMBER_CONSTANTS;

  public static final Angle DEPLOY_POSITION;
  public static final Angle CLIMBED_POSITION;

  public static final Time DEPLOY_WAIT;
  public static final Time SWITCH_DEBOUNCE;

  public static final Map<ClimberState, Setpoint<VoltageUnit>> CLIMBER_STATES;

  static {
    DEPLOY_POSITION = Rotations.of(20.0 / (2 * Math.PI) / 24.0);
    CLIMBED_POSITION = Rotations.of(410.0 / (2 * Math.PI) / 24.0);

    DEPLOY_WAIT = Seconds.of(1.1);
    SWITCH_DEBOUNCE = Seconds.of(0.25);

    CLIMBER_CONSTANTS =
        GenericRollerConstants.builder()
            .withMotor(
                MotorConfig.builder()
                    .withCanId(50)
                    .withBus(V2_RedundancyConstants.DRIVE_BUS)
                    .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                    .withNeutralMode(NeutralMode.COAST)
                    .withCurrentLimits(
                        CurrentLimits.builder()
                            .withSupplyCurrentLimit(Amps.of(40.0))
                            .withStatorCurrentLimit(Amps.of(80.0))
                            .build())
                    .withGearRatio(24.0)
                    .withOpenLoopRamps(
                        new OpenLoopRamps(Seconds.of(0.0), Seconds.of(0.25), Seconds.of(0.0)))
                    .withEnableFOC(true)
                    .build())
            .withRollerGearbox(DCMotor.getKrakenX60Foc(1))
            .withPlant(
                PlantCharacterization.ofInertia(
                        DCMotor.getKrakenX60Foc(1), 24.0, KilogramSquareMeters.of(0.004))
                    .build())
            .withVoltageOffsetStep(Volts.of(1))
            .build();

    CLIMBER_STATES =
        Map.of(
            ClimberState.STOP, voltage(Volts.of(0)),
            ClimberState.DEPLOY, voltage(Volts.of(1)),
            ClimberState.CLIMB, voltage(Volts.of(12)),
            ClimberState.CLIMB_MANUAL, voltage(Volts.of(4)));
  }

  private static Setpoint<VoltageUnit> voltage(Voltage voltage) {
    return new Setpoint<>(
        voltage, CLIMBER_CONSTANTS.voltageOffsetStep, Volts.of(-12.0), Volts.of(12.0));
  }

  public enum ClimberState {
    STOP,
    DEPLOY,
    CLIMB,
    CLIMB_MANUAL
  }
}
