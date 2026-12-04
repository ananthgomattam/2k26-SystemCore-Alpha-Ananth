package first.robot.v2_Redundancy.subsystems.climber;

public class V2_RedundancyClimberSwitchesIOSim implements V2_RedundancyClimberSwitchesIO {

  private boolean switchOneSim;
  private boolean switchTwoSim;

  public void setTouchingCage(boolean isTouchingCage) {
    switchOneSim = isTouchingCage;
    switchTwoSim = isTouchingCage;
  }

  @Override
  public void updateInputs(V2_RedundancyClimberSwitchesIOInputs inputs) {
    inputs.switchOne = switchOneSim;
    inputs.switchTwo = switchTwoSim;
  }
}
