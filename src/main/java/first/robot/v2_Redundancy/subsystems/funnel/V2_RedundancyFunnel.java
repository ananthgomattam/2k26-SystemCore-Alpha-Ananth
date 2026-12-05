package first.robot.v2_Redundancy.subsystems.funnel;

import static org.wpilib.units.Units.Radians;

import edu.wpi.team190.gompeilib.io.encoder.interfaces.AbsoluteEncoderIO;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.AbsoluteEncoderArm;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
import first.robot.v2_Redundancy.subsystems.funnel.V2_RedundancyFunnelConstants.ClapDaddyState;
import first.robot.v2_Redundancy.subsystems.funnel.V2_RedundancyFunnelConstants.FunnelRollerState;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.units.measure.Angle;

public class V2_RedundancyFunnel implements Mechanism {

  private final AbsoluteEncoderArm clapDaddy;
  private final GenericRoller funnelRoller;
  private final V2_RedundancyCoralSensorIO sensorIO;
  private final V2_RedundancyCoralSensorIOInputsAutoLogged sensorInputs =
      new V2_RedundancyCoralSensorIOInputsAutoLogged();

  @Getter private ClapDaddyState clapDaddyState = ClapDaddyState.CLOSED;

  private ClapDaddyState appliedClapDaddyState = ClapDaddyState.CLOSED;

  @Getter private FunnelRollerState rollerState = FunnelRollerState.STOP;

  public V2_RedundancyFunnel(
      MotorIOFactory clapDaddyIOFactory,
      AbsoluteEncoderIO encoderIO,
      V2_RedundancyCoralSensorIO sensorIO,
      MotorIOFactory rollerIOFactory) {

    clapDaddy =
        new AbsoluteEncoderArm(
            clapDaddyIOFactory,
            this,
            "Clap Daddy",
            V2_RedundancyFunnelConstants.CLAP_DADDY_CONSTANTS,
            encoderIO);
    funnelRoller =
        new GenericRoller(
            rollerIOFactory, this, V2_RedundancyFunnelConstants.ROLLER_CONSTANTS, "Roller");
    this.sensorIO = sensorIO;

    clapDaddy.seedPositionFromEncoder();
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void periodic() {
    sensorIO.updateInputs(sensorInputs);
    Logger.processInputs("Funnel/Coral Sensor", sensorInputs);

    clapDaddy.setPositionGoal(V2_RedundancyFunnelConstants.CLAP_DADDY_STATES.get(clapDaddyState));
    funnelRoller.setVoltageGoal(V2_RedundancyFunnelConstants.ROLLER_STATES.get(rollerState));

    appliedClapDaddyState = clapDaddyState;

    Logger.recordOutput("Funnel/Clap Daddy/State", clapDaddyState.toString());
    Logger.recordOutput("Funnel/Roller/State", rollerState.toString());

    clapDaddy.periodic();
    funnelRoller.periodic();
  }

  public Angle getClapDaddyAngle() {
    return Radians.of(clapDaddy.getPosition().in(Radians));
  }

  public boolean hasCoral() {
    return sensorInputs.hasCoral;
  }

  public boolean clapDaddyAtGoal() {
    return clapDaddyState == appliedClapDaddyState && clapDaddy.atPositionGoal();
  }

  public Command setClapDaddyState(ClapDaddyState state) {
    return Command.noRequirements(coroutine -> clapDaddyState = state)
        .named("Clap Daddy: Set State To " + state);
  }

  public Command toggleClapDaddy() {
    return Command.noRequirements(
            coroutine ->
                clapDaddyState =
                    clapDaddyState == ClapDaddyState.CLOSED
                        ? ClapDaddyState.OPENED
                        : ClapDaddyState.CLOSED)
        .named("Clap Daddy: Toggle");
  }

  public Command setRollerState(FunnelRollerState state) {
    return Command.noRequirements(coroutine -> rollerState = state)
        .named("Funnel Roller: Set State To " + state);
  }

  public Command waitUntilClapDaddyAtGoal() {
    return Command.waitUntil(this::clapDaddyAtGoal).named("Clap Daddy: Wait Until At Goal");
  }
}
