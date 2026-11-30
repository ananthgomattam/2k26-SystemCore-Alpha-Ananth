package first.robot.v2_Redundancy.subsystems.funnel;

import org.wpilib.hardware.discrete.DigitalInput;

public class V2_RedundancyCoralSensorIODigital implements V2_RedundancyCoralSensorIO {

  private final DigitalInput sensor;

  public V2_RedundancyCoralSensorIODigital() {
    sensor = new DigitalInput(0);
  }

  @Override
  public void updateInputs(V2_RedundancyCoralSensorIOInputs inputs) {
    inputs.hasCoral = sensor.get();
  }
}
