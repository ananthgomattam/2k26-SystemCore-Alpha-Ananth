package first.robot.v2_Redundancy.subsystems.elevator;

import static org.wpilib.units.Units.Meters;

import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.robot.mechanisms.extension.HomingExtension;
import first.robot.v2_Redundancy.subsystems.elevator.V2_RedundancyElevatorConstants.ElevatorPosition;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.units.measure.Distance;

public class V2_RedundancyElevator implements Mechanism {

  private final HomingExtension elevator;
  private ElevatorPosition goal = ElevatorPosition.STOW;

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
    elevator.periodic();
    Logger.recordOutput(getName() + "/Goal", goal);
  }

  public Command goTo(ElevatorPosition position) {
    return this.run(
            coroutine -> {
              goal = position;
              elevator.setPositionGainSlot(
                  position == ElevatorPosition.STOW ? GainSlot.ONE : GainSlot.ZERO);
              elevator.setPositionGoal(position.height);
              coroutine.waitUntil(() -> elevator.atPositionGoal());
            })
        .named("Elevator: Go To " + position);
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
              coroutine.await(goTo(ElevatorPosition.STOW));
              coroutine.await(elevator.home());
            })
        .named("Elevator: Home");
  }
}
