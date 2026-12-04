package first.robot.v2_Redundancy.subsystems.elevator;

import static org.wpilib.units.Units.Meters;

import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.robot.mechanisms.extension.HomingExtension;
import first.robot.v2_Redundancy.subsystems.elevator.V2_RedundancyElevatorConstants.ElevatorState;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.units.measure.Distance;

public class V2_RedundancyElevator implements Mechanism {

  private final HomingExtension elevator;
  @Getter private ElevatorState elevatorState = ElevatorState.STOW;
  private ElevatorState appliedState = ElevatorState.STOW;

  public V2_RedundancyElevator(MotorIOFactory ioFactory) {
    elevator =
        new HomingExtension(
            ioFactory,
            this,
            "Elevator",
            V2_RedundancyElevatorConstants.ELEVATOR_CONSTANTS,
            V2_RedundancyElevatorConstants.ELEVATOR_HOMING);

    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void periodic() {
    if (elevatorState != ElevatorState.ZERO) {
      elevator.setPositionGainSlot(
          elevatorState == ElevatorState.STOW ? GainSlot.ONE : GainSlot.ZERO);
      elevator.setPositionGoal(V2_RedundancyElevatorConstants.ELEVATOR_STATES.get(elevatorState));
    }
    elevator.periodic();
    appliedState = elevatorState;

    Logger.recordOutput("Elevator/State", elevatorState.toString());
  }

  public Command setElevatorState(ElevatorState state) {
    if (state == ElevatorState.ZERO) {
      throw new IllegalArgumentException("Use zeroElevator() to home the elevator");
    }
    return Command.noRequirements(
            coroutine -> {
              elevatorState = state;
            })
        .named("Elevator: Set State To " + state);
  }

  public boolean atGoal() {
    return elevatorState == appliedState && elevator.atPositionGoal();
  }

  public Command waitUntilAtGoal() {
    return Command.waitUntil(this::atGoal).named("Elevator: Wait Until At Goal");
  }

  public Distance getElevatorPosition() {
    return Meters.of(elevator.getPosition().in(Meters));
  }

  public Command zeroElevator() {
    return Command.noRequirements(
            coroutine -> {
              elevatorState = ElevatorState.STOW;
              coroutine.waitUntil(() -> elevatorState != ElevatorState.STOW || atGoal());
              if (elevatorState != ElevatorState.STOW) {
                return;
              }
              elevatorState = ElevatorState.ZERO;
              coroutine.await(elevator.home());
              elevatorState = ElevatorState.STOW;
            })
        .whenCanceled(() -> elevatorState = ElevatorState.STOW)
        .named("Elevator: Home To STOW Hard Stop");
  }
}
