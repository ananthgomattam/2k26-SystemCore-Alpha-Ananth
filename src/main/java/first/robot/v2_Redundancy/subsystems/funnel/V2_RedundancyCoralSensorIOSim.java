package first.robot.v2_Redundancy.subsystems.funnel;

public class V2_RedundancyCoralSensorIOSim implements V2_RedundancyCoralSensorIO {

  private boolean hasCoral = false;

  public void setHasCoral(boolean hasCoral) {
    this.hasCoral = hasCoral;
  }

  @Override
  public void updateInputs(V2_RedundancyCoralSensorIOInputs inputs) {
    inputs.hasCoral = hasCoral;
  }
}
