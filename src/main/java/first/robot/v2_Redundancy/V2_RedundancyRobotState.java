package first.robot.v2_Redundancy;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import edu.wpi.team190.gompeilib.localization.FieldZone;
import edu.wpi.team190.gompeilib.localization.Localization;
import first.robot.util.AllianceFlipUtil;
import first.robot.util.NTPrefixes;
import first.robot.v2_Redundancy.V2_RedundancyFieldConstants.Reef.FaceSetpoints;
import java.util.List;
import java.util.Set;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.system.Timer;

public class V2_RedundancyRobotState {
  private static final FieldZone globalZone = new FieldZone(Set.of());

  @Getter private static ReefPost reefPost = ReefPost.LEFT;
  @Getter private static ReefLevel reefLevel = ReefLevel.L4;

  @Getter private static FaceSetpoints closestFace;

  @Getter private static Pose2d coralAlignment;
  @Getter private static Pose2d algaeAlignment;

  @Getter private static boolean atCoralSetpoint;
  @Getter private static boolean atAlgaeSetpoint;

  private static final Localization localization =
      new Localization(
          List.of(globalZone), V2_RedundancyConstants.DRIVE_CONSTANTS.driveConfig.kinematics(), 2);

  public static void periodic(Rotation2d robotHeading, SwerveModulePosition[] modulePositions) {
    localization.addOdometryObservation(Timer.getTimestamp(), robotHeading, modulePositions);
    Logger.recordOutput(NTPrefixes.POSE_DATA + "Global Pose", getGlobalPose());

    Translation2d robot = getGlobalPose().getTranslation();
    List<FaceSetpoints> reefFaces =
        AllianceFlipUtil.shouldFlip()
            ? V2_RedundancyFieldConstants.Reef.RED_FACES
            : V2_RedundancyFieldConstants.Reef.BLUE_FACES;

    FaceSetpoints best = reefFaces.get(0);
    double bestDistance = robot.getDistance(best.center().getTranslation());

    for (FaceSetpoints face : reefFaces) {
      double distance = robot.getDistance(face.center().getTranslation());
      if (distance < bestDistance) {
        best = face;
        bestDistance = distance;
      }
    }
    closestFace = best;

    coralAlignment =
        reefLevel == ReefLevel.L1
            ? closestFace.center()
            : reefPost == ReefPost.LEFT ? closestFace.left() : closestFace.right();
    algaeAlignment = closestFace.algae();

    atCoralSetpoint = isAt(coralAlignment);
    atAlgaeSetpoint = isAt(algaeAlignment);

    Logger.recordOutput("RobotState/Reef/Closest Tag", closestFace.tag());
    Logger.recordOutput("RobotState/Reef/Coral Alignment", coralAlignment);
    Logger.recordOutput("RobotState/Reef/Algae Alignment", algaeAlignment);
    Logger.recordOutput("RobotState/Reef/At Coral Setpoint", atCoralSetpoint);
    Logger.recordOutput("RobotState/Reef/At Algae Setpoint", atAlgaeSetpoint);
    Logger.recordOutput("RobotState/Reef/Post", reefPost.toString());
    Logger.recordOutput("RobotState/Reef/Level", reefLevel.toString());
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

  public static Command setReefPost(ReefPost post) {
    return Command.noRequirements(coroutine -> reefPost = post)
        .named("Robot State: Set Reef Post To " + post.toString());
  }

  public static Command setReefLevel(ReefLevel level) {
    return Command.noRequirements(coroutine -> reefLevel = level)
        .named("Robot State: Set Reef Level To" + level.toString());
  }

  private static boolean isAt(Pose2d target) {
    Pose2d robot = getGlobalPose();

    double distance = robot.getTranslation().getDistance(target.getTranslation());
    double headingError = Math.abs(robot.getRotation().minus(target.getRotation()).getRadians());

    return distance
            <= V2_RedundancyConstants.AUTO_ALIGN_CONSTANTS.linearThreshold().get().in(Meters)
        && headingError
            <= V2_RedundancyConstants.AUTO_ALIGN_CONSTANTS.angularThreshold().get().in(Radians);
  }

  public enum ReefPost {
    LEFT,
    RIGHT
  }

  public enum ReefLevel {
    L1,
    L2,
    L3,
    L4
  }
}
