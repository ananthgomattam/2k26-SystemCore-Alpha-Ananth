package first.robot.v2_Redundancy.subsystems.climber;

import org.littletonrobotics.junction.AutoLog;

public interface V2_RedundancyClimberSwitchesIO {
  @AutoLog
  class V2_RedundancyClimberSwitchesIOInputs {
    public boolean switchOne = false;
    public boolean switchTwo = false;
  }

  default void updateInputs(V2_RedundancyClimberSwitchesIOInputs inputs) {}
}
