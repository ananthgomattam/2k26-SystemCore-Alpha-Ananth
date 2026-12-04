package first.robot.v2_Redundancy.subsystems.climber;

import static org.wpilib.units.Units.Seconds;

import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
import first.robot.v2_Redundancy.subsystems.climber.V2_RedundancyClimberConstants.ClimberState;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.Angle;

public class V2_RedundancyClimber implements Mechanism {

  private final GenericRoller climber;
  private final V2_RedundancyClimberSwitchesIO switchesIO;
  private final V2_RedundancyClimberSwitchesIOInputsAutoLogged switchesInputs =
      new V2_RedundancyClimberSwitchesIOInputsAutoLogged();

  @Getter private ClimberState climberState = ClimberState.STOP;

  @Getter private boolean override = false;
  @Getter private boolean ready = false;

  private final Debouncer bothPressed =
      new Debouncer(
          V2_RedundancyClimberConstants.SWITCH_DEBOUNCE.in(Seconds), Debouncer.DebounceType.RISING);

  public V2_RedundancyClimber(
      MotorIOFactory climberIOFactory, V2_RedundancyClimberSwitchesIO switchesIO) {
    climber =
        new GenericRoller(
            climberIOFactory, this, V2_RedundancyClimberConstants.CLIMBER_CONSTANTS, "Winch");
    this.switchesIO = switchesIO;
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void periodic() {
    switchesIO.updateInputs(switchesInputs);
    Logger.processInputs("Climber/Switches", switchesInputs);

    ready = override || bothPressed.calculate(switchesInputs.switchOne && switchesInputs.switchTwo);

    climber.setVoltageGoal(V2_RedundancyClimberConstants.CLIMBER_STATES.get(climberState));
    climber.periodic();

    Logger.recordOutput("Climber/State", climberState.toString());
    Logger.recordOutput("Climber/Ready", ready);
    Logger.recordOutput("Climber/Override", override);
    Logger.recordOutput("Climber/Position", getPosition());
  }

  public Angle getPosition() {
    return climber.core().getMotors().leader().position;
  }

  public boolean isDeployed() {
    return getPosition().gte(V2_RedundancyClimberConstants.DEPLOY_POSITION);
  }

  public boolean isClimbed() {
    return getPosition().gte(V2_RedundancyClimberConstants.CLIMBED_POSITION);
  }

  public Command setClimberState(ClimberState state) {
    return Command.noRequirements(coroutine -> climberState = state)
        .named("Climber: Set State To " + state.toString());
  }

  public Command setOverride(boolean value) {
    return Command.noRequirements(coroutine -> override = value)
        .named("Climber: Set Override To " + value);
  }

  public Command deploy() {
    return Command.noRequirements(
            coroutine -> {
              climberState = ClimberState.DEPLOY;
              coroutine.waitUntil(this::isDeployed);
              climberState = ClimberState.STOP;
            })
        .whenCanceled(() -> climberState = ClimberState.STOP)
        .named("Climber: Deploy");
  }

  public Command climb() {
    return Command.noRequirements(
            coroutine -> {
              climberState = ClimberState.CLIMB;
              coroutine.waitUntil(this::isClimbed);
              climberState = ClimberState.STOP;
            })
        .whenCanceled(() -> climberState = ClimberState.STOP)
        .named("Climber: Climb");
  }
}
