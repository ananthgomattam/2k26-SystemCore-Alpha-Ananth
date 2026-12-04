package first.robot.v2_Redundancy.subsystems.climber;

import org.wpilib.hardware.discrete.DigitalInput;

public class V2_RedundancyClimberSwitchesIODigital implements V2_RedundancyClimberSwitchesIO {

  private final DigitalInput switchOneDigital;
  private final DigitalInput switchTwoDigital;

  public V2_RedundancyClimberSwitchesIODigital() {
    switchOneDigital = new DigitalInput(1);
    switchTwoDigital = new DigitalInput(2);
  }

  @Override
  public void updateInputs(V2_RedundancyClimberSwitchesIOInputs inputs) {
    inputs.switchOne = switchOneDigital.get();
    inputs.switchTwo = switchTwoDigital.get();
  }
}
