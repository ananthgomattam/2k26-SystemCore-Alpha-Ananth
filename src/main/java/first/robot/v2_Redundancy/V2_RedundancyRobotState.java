package first.robot.v2_Redundancy;

import edu.wpi.team190.gompeilib.localization.FieldZone;
import edu.wpi.team190.gompeilib.localization.Localization;
import first.robot.util.NTPrefixes;
import java.util.List;
import java.util.Set;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.system.Timer;

public class V2_RedundancyRobotState {
  private static final FieldZone globalZone = new FieldZone(Set.of());

  private static final Localization localization =
      new Localization(
          List.of(globalZone), V2_RedundancyConstants.DRIVE_CONSTANTS.driveConfig.kinematics(), 2);

  public static void periodic(Rotation2d robotHeading, SwerveModulePosition[] modulePositions) {
    localization.addOdometryObservation(Timer.getTimestamp(), robotHeading, modulePositions);
    Logger.recordOutput(NTPrefixes.POSE_DATA + "Global Pose", getGlobalPose());
  }

  public static Pose2d getGlobalPose() {
    return localization.getEstimatedPose(globalZone);
  }

  public static Rotation2d getHeading() {
    return localization.getHeading();
  }

  public static void resetPose(Pose2d pose) {
    localization.resetPose(pose);
  }
}
