package first.robot;

public final class RobotConfig {
  public static final RobotType ROBOT = RobotType.V2_Redundancy_SIM;

  public enum RobotType {
    V3_Horse,
    V3_Horse_SIM,
    V2_Redundancy,
    V2_Redundancy_SIM;

    RobotType() {}
  }
}
