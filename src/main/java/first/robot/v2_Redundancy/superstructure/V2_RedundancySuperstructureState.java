package first.robot.v2_Redundancy.superstructure;

import first.robot.v2_Redundancy.subsystems.elevator.V2_RedundancyElevatorConstants.ElevatorState;
import first.robot.v2_Redundancy.subsystems.funnel.V2_RedundancyFunnelConstants.ClapDaddyState;
import first.robot.v2_Redundancy.subsystems.funnel.V2_RedundancyFunnelConstants.FunnelRollerState;
import first.robot.v2_Redundancy.subsystems.intake.V2_RedundancyIntakeConstants.IntakeExtensionState;
import first.robot.v2_Redundancy.subsystems.intake.V2_RedundancyIntakeConstants.IntakeRollerState;
import first.robot.v2_Redundancy.subsystems.manipulator.V2_RedundancyManipulatorConstants.ManipulatorArmState;
import first.robot.v2_Redundancy.subsystems.manipulator.V2_RedundancyManipulatorConstants.ManipulatorRollerState;
import lombok.Getter;

@Getter
public enum V2_RedundancySuperstructureState {
  START(
      ElevatorState.STOW,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  STOW_DOWN(
      ElevatorState.STOW,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  STOW_UP(
      ElevatorState.STOW,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_UP,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  L1(
      ElevatorState.L1,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  L2(
      ElevatorState.L2,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  L3(
      ElevatorState.L3,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  L4(
      ElevatorState.L4,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  L4_PLUS(
      ElevatorState.L4_PLUS,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  INTAKE_STATION(
      ElevatorState.STOW,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.INTAKE,
      IntakeRollerState.STOP,
      ManipulatorRollerState.CORAL_INTAKE),
  SCORE_L1(
      ElevatorState.L1,
      ClapDaddyState.OPENED,
      IntakeExtensionState.L1_EXT,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.CORAL_L1),
  SCORE_L2(
      ElevatorState.L2,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.CORAL_SCORE),
  SCORE_L3(
      ElevatorState.L3,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.CORAL_SCORE),
  SCORE_L4(
      ElevatorState.L4,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.CORAL_L4),
  SCORE_L4_PLUS(
      ElevatorState.L4_PLUS,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.CORAL_SCORE),
  FLOOR_ACQUISITION(
      ElevatorState.ALGAE_FLOOR_INTAKE,
      ClapDaddyState.OPENED,
      IntakeExtensionState.INTAKE,
      ManipulatorArmState.FLOOR_INTAKE,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  INTAKE_FLOOR(
      ElevatorState.ALGAE_FLOOR_INTAKE,
      ClapDaddyState.OPENED,
      IntakeExtensionState.INTAKE,
      ManipulatorArmState.FLOOR_INTAKE,
      FunnelRollerState.STOP,
      IntakeRollerState.INTAKE,
      ManipulatorRollerState.ALGAE_INTAKE),
  REEF_ACQUISITION_L2(
      ElevatorState.ALGAE_INTAKE_BOTTOM,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  REEF_ACQUISITION_L3(
      ElevatorState.ALGAE_INTAKE_TOP,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  INTAKE_REEF_L2(
      ElevatorState.ALGAE_INTAKE_BOTTOM,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.REEF_INTAKE,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.ALGAE_INTAKE),
  INTAKE_REEF_L3(
      ElevatorState.ALGAE_INTAKE_TOP,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.REEF_INTAKE,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.ALGAE_INTAKE),
  DROP_REEF_L2(
      ElevatorState.ALGAE_INTAKE_BOTTOM,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.ALGAE_REMOVE),
  DROP_REEF_L3(
      ElevatorState.ALGAE_INTAKE_TOP,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.ALGAE_REMOVE),
  BARGE(
      ElevatorState.ALGAE_SCORE,
      ClapDaddyState.CLOSED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_UP,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  SCORE_BARGE(
      ElevatorState.ALGAE_SCORE,
      ClapDaddyState.CLOSED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_UP,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.ALGAE_SCORE),
  PROCESSOR(
      ElevatorState.STOW,
      ClapDaddyState.CLOSED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.PROCESSOR,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  SCORE_PROCESSOR(
      ElevatorState.STOW,
      ClapDaddyState.CLOSED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.PROCESSOR,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.ALGAE_SCORE),
  INTERMEDIATE_WAIT_FOR_ELEVATOR(
      ElevatorState.ALGAE_MID,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  INTERMEDIATE_WAIT_FOR_ARM(
      ElevatorState.ALGAE_MID,
      ClapDaddyState.OPENED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  FUNNEL_CLOSE_WITH_STOW_UP(
      ElevatorState.STOW,
      ClapDaddyState.CLOSED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_UP,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  FUNNEL_CLOSE_WITH_STOW_DOWN(
      ElevatorState.STOW,
      ClapDaddyState.CLOSED,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP),
  CLIMB(
      ElevatorState.STOW,
      ClapDaddyState.CLIMB,
      IntakeExtensionState.STOW,
      ManipulatorArmState.STOW_DOWN,
      FunnelRollerState.STOP,
      IntakeRollerState.STOP,
      ManipulatorRollerState.STOP);

  private final ElevatorState elevatorState;
  private final ClapDaddyState clapDaddyState;
  private final IntakeExtensionState intakeExtensionState;
  private final ManipulatorArmState manipulatorArmState;
  private final FunnelRollerState funnelRollerState;
  private final IntakeRollerState intakeRollerState;
  private final ManipulatorRollerState manipulatorRollerState;

  V2_RedundancySuperstructureState(
      ElevatorState elevatorState,
      ClapDaddyState clapDaddyState,
      IntakeExtensionState intakeExtensionState,
      ManipulatorArmState manipulatorArmState,
      FunnelRollerState funnelRollerState,
      IntakeRollerState intakeRollerState,
      ManipulatorRollerState manipulatorRollerState) {
    this.elevatorState = elevatorState;
    this.clapDaddyState = clapDaddyState;
    this.intakeExtensionState = intakeExtensionState;
    this.manipulatorArmState = manipulatorArmState;
    this.funnelRollerState = funnelRollerState;
    this.intakeRollerState = intakeRollerState;
    this.manipulatorRollerState = manipulatorRollerState;
  }
}
