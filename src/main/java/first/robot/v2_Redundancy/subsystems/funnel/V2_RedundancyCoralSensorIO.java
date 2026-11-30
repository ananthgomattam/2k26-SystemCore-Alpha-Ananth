package first.robot.v2_Redundancy.subsystems.funnel;

import org.littletonrobotics.junction.AutoLog;

public interface V2_RedundancyCoralSensorIO {
  @AutoLog
  class V2_RedundancyCoralSensorIOInputs {
    public boolean hasCoral = false;
  }

  default void updateInputs(V2_RedundancyCoralSensorIOInputs inputs) {}
}
