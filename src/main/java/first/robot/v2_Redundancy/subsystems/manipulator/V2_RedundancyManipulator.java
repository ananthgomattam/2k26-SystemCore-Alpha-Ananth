package first.robot.v2_Redundancy.subsystems.manipulator;

import static org.wpilib.units.Units.Radians;

import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.HomingArm;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
import first.robot.v2_Redundancy.subsystems.manipulator.V2_RedundancyManipulatorConstants.ManipulatorArmState;
import first.robot.v2_Redundancy.subsystems.manipulator.V2_RedundancyManipulatorConstants.ManipulatorRollerState;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.units.measure.Angle;

public class V2_RedundancyManipulator implements Mechanism {

  private final HomingArm arm;
  private final GenericRoller roller;

  @Getter private ManipulatorArmState armState = ManipulatorArmState.STOW_DOWN;
  private ManipulatorArmState appliedArmState = ManipulatorArmState.STOW_DOWN;

  @Getter private ManipulatorRollerState rollerState = ManipulatorRollerState.STOP;

  @Getter private boolean hasAlgae = false;

  public V2_RedundancyManipulator(MotorIOFactory armIOFactory, MotorIOFactory rollerIOFactory) {

    arm =
        new HomingArm(
            armIOFactory,
            this,
            "Arm",
            V2_RedundancyManipulatorConstants.ARM_CONSTANTS,
            V2_RedundancyManipulatorConstants.ARM_HOMING);
    roller =
        new GenericRoller(
            rollerIOFactory, this, V2_RedundancyManipulatorConstants.ROLLER_CONSTANTS, "Roller");

    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void periodic() {

    if (armState != ManipulatorArmState.ZERO) {
      arm.setPositionGainSlot(hasAlgae ? GainSlot.ONE : GainSlot.ZERO);
      arm.setPositionGoal(V2_RedundancyManipulatorConstants.ARM_STATES.get(armState));
    }

    arm.periodic();
    appliedArmState = armState;

    roller.setVoltageGoal(V2_RedundancyManipulatorConstants.ROLLER_STATES.get(rollerState));
    roller.periodic();

    Logger.recordOutput("Manipulator/Roller/State", rollerState.toString());
    Logger.recordOutput("Manipulator/Arm/State", armState.toString());
    Logger.recordOutput("Manipulator/Has Algae", hasAlgae);
  }

  public Command setArmState(ManipulatorArmState state) {
    if (state == ManipulatorArmState.ZERO) {
      throw new IllegalArgumentException("Use zeroArm() to home the arm");
    }
    return Command.noRequirements(
            coroutine -> {
              armState = state;
            })
        .named("Manipulator Arm: Set State To " + state);
  }

  public Command setRollerState(ManipulatorRollerState state) {
    return Command.noRequirements(coroutine -> rollerState = state)
        .named("Manipulator Roller: Set State To " + state);
  }

  public Command setHasAlgae(boolean value) {
    return Command.noRequirements(coroutine -> hasAlgae = value)
        .named("Manipulator: Set Has Algae To " + value);
  }

  public Angle getArmAngle() {
    return Radians.of(arm.getPosition().in(Radians));
  }

  public boolean armAtGoal() {
    return armState == appliedArmState && arm.atPositionGoal();
  }

  public Command waitUntilArmAtGoal() {
    return Command.waitUntil(this::armAtGoal).named("Manipulator Arm: Wait Until At Goal");
  }

  public Command zeroArm() {
    return Command.noRequirements(
            coroutine -> {
              armState = ManipulatorArmState.STOW_DOWN;
              coroutine.waitUntil(() -> armState != ManipulatorArmState.STOW_DOWN || armAtGoal());
              if (armState != ManipulatorArmState.STOW_DOWN) {
                return;
              }
              armState = ManipulatorArmState.ZERO;
              coroutine.await(arm.home());
              armState = ManipulatorArmState.STOW_DOWN;
            })
        .whenCanceled(() -> armState = ManipulatorArmState.STOW_DOWN)
        .named("Manipulator Arm: Home To STOW Hard Stop");
  }
}
