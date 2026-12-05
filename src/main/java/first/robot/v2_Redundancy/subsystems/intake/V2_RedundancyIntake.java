package first.robot.v2_Redundancy.subsystems.intake;

import static org.wpilib.units.Units.Meters;

import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.robot.mechanisms.extension.HomingExtension;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
import first.robot.v2_Redundancy.subsystems.intake.V2_RedundancyIntakeConstants.IntakeExtensionState;
import first.robot.v2_Redundancy.subsystems.intake.V2_RedundancyIntakeConstants.IntakeRollerState;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.units.measure.Distance;

public class V2_RedundancyIntake implements Mechanism {

  private final HomingExtension extension;
  private final GenericRoller roller;

  @Getter private IntakeExtensionState extensionState = IntakeExtensionState.STOW;
  private IntakeExtensionState appliedExtensionState = IntakeExtensionState.STOW;

  @Getter private IntakeRollerState rollerState = IntakeRollerState.STOP;

  public V2_RedundancyIntake(MotorIOFactory extensionIOFactory, MotorIOFactory rollerIOFactory) {
    extension =
        new HomingExtension(
            extensionIOFactory,
            this,
            "Extension",
            V2_RedundancyIntakeConstants.EXTENSION_CONSTANTS,
            V2_RedundancyIntakeConstants.EXTENSION_HOMING);
    roller =
        new GenericRoller(
            rollerIOFactory, this, V2_RedundancyIntakeConstants.ROLLER_CONSTANTS, "Roller");
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void periodic() {
    if (extensionState != IntakeExtensionState.ZERO) {
      extension.setPositionGoal(V2_RedundancyIntakeConstants.EXTENSION_STATES.get(extensionState));
    }
    extension.periodic();
    appliedExtensionState = extensionState;

    roller.setVoltageGoal(V2_RedundancyIntakeConstants.ROLLER_STATES.get(rollerState));
    roller.periodic();

    Logger.recordOutput("Intake/Extension/State", extensionState.toString());
    Logger.recordOutput("Intake/Roller/State", rollerState.toString());
  }

  public Command setExtensionState(IntakeExtensionState state) {
    if (state == IntakeExtensionState.ZERO) {
      throw new IllegalArgumentException("Use zeroExtension() to home the intake");
    }
    return Command.noRequirements(
            coroutine -> {
              extensionState = state;
            })
        .named("Intake Extension: Set State To " + state);
  }

  public Command setRollerState(IntakeRollerState state) {
    return Command.noRequirements(coroutine -> rollerState = state)
        .named("Intake Roller: Set State To " + state);
  }

  public Distance getExtensionPosition() {
    return Meters.of(extension.getPosition().in(Meters));
  }

  public boolean extensionAtGoal() {
    return extensionState == appliedExtensionState && extension.atPositionGoal();
  }

  public Command waitUntilExtensionAtGoal() {
    return Command.waitUntil(this::extensionAtGoal).named("Intake Extension: Wait Until At Goal");
  }

  public Command zeroExtension() {
    return Command.noRequirements(
            coroutine -> {
              extensionState = IntakeExtensionState.STOW;
              coroutine.waitUntil(
                  () -> extensionState != IntakeExtensionState.STOW || extensionAtGoal());
              if (extensionState != IntakeExtensionState.STOW) {
                return;
              }
              extensionState = IntakeExtensionState.ZERO;
              coroutine.await(extension.home());
              extensionState = IntakeExtensionState.STOW;
            })
        .whenCanceled(() -> extensionState = IntakeExtensionState.STOW)
        .named("Intake Extension: Home To STOW Hard Stop");
  }
}
