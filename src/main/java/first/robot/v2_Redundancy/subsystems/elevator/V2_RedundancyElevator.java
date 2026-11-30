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
  @Getter private ElevatorState state = ElevatorState.STOW;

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
    if (state != ElevatorState.HOMING) {
      elevator.setPositionGainSlot(state == ElevatorState.STOW ? GainSlot.ONE : GainSlot.ZERO);
      elevator.setPositionGoal(V2_RedundancyElevatorConstants.ELEVATOR_POSITIONS.get(state));
    }
    elevator.periodic();
    Logger.recordOutput(getName() + "/State", state);
  }

  public Command goTo(ElevatorState target) {
    if (target == ElevatorState.HOMING) {
      throw new IllegalArgumentException("Use home() to home the elevator");
    }
    return this.run(
            coroutine -> {
              state = target;
              coroutine.yield();
              coroutine.waitUntil(elevator::atPositionGoal);
            })
        .named("Elevator: Go To " + target);
  }

  public boolean atGoal() {
    return elevator.atPositionGoal();
  }

  public Distance getPosition() {
    return Meters.of(elevator.getPosition().in(Meters));
  }

  public Command home() {
    return this.run(
            coroutine -> {
              coroutine.await(goTo(ElevatorState.STOW));
              state = ElevatorState.HOMING;
              coroutine.await(elevator.home());
              state = ElevatorState.STOW;
            })
        .whenCanceled(() -> state = ElevatorState.STOW)
        .named("Elevator: Home");
  }
}
