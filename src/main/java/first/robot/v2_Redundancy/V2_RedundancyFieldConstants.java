package first.robot.v2_Redundancy;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.Units;

public class V2_RedundancyFieldConstants {
  public static final double FIELD_LENGTH = Units.inchesToMeters(690.876);
  public static final double FIELD_WIDTH = Units.inchesToMeters(317);

  public static Pose2d flip(Pose2d pose) {
    return new Pose2d(
        FIELD_LENGTH - pose.getX(),
        FIELD_WIDTH - pose.getY(),
        pose.getRotation().rotateBy(Rotation2d.PI));
  }

  public static Translation2d flip(Translation2d translation) {
    return new Translation2d(FIELD_LENGTH - translation.getX(), FIELD_WIDTH - translation.getY());
  }

  public static class Reef {
    public static final Translation2d CENTER =
        new Translation2d(Units.inchesToMeters(176.746), Units.inchesToMeters(158.501));

    public static final double BRANCH_OFFSET_Y = Units.inchesToMeters(6.469);
    public static final double BRANCH_OFFSET_X = Units.inchesToMeters(34.5 / 2.0);
    public static final double ALGAE_OFFSET_X = BRANCH_OFFSET_X + Units.inchesToMeters(2.0);

    private static final Pose2d[] BLUE_FACE_POSES = {
      inches(144.003, 158.500, 180),
      inches(160.373, 186.857, 120),
      inches(193.116, 186.858, 60),
      inches(209.489, 158.502, 0),
      inches(193.118, 130.145, -60),
      inches(160.375, 130.144, -120)
    };
    private static final int[] BLUE_FACE_TAGS = {18, 19, 20, 21, 22, 17};
    private static final int[] RED_FACE_TAGS = {7, 6, 11, 10, 9, 8};

    public record FaceSetpoints(
        int tag, Pose2d left, Pose2d right, Pose2d algae, Pose2d center, boolean highAlgae) {
      public FaceSetpoints flipped(int redTag) {
        return new FaceSetpoints(
            redTag, flip(left), flip(right), flip(algae), flip(center), highAlgae);
      }
    }

    public static final List<FaceSetpoints> BLUE_FACES;
    public static final List<FaceSetpoints> RED_FACES;

    static {
      List<FaceSetpoints> blue = new ArrayList<>();
      List<FaceSetpoints> red = new ArrayList<>();
      for (int i = 0; i < BLUE_FACE_POSES.length; i++) {
        Pose2d face = BLUE_FACE_POSES[i];
        FaceSetpoints setpoints =
            new FaceSetpoints(
                BLUE_FACE_TAGS[i],
                offset(face, BRANCH_OFFSET_X, -BRANCH_OFFSET_Y),
                offset(face, BRANCH_OFFSET_X, BRANCH_OFFSET_Y),
                offset(face, ALGAE_OFFSET_X, 0.0),
                offset(face, BRANCH_OFFSET_X, 0.0),
                i % 2 == 0);
        blue.add(setpoints);
        red.add(setpoints.flipped(RED_FACE_TAGS[i]));
      }
      BLUE_FACES = Collections.unmodifiableList(blue);
      RED_FACES = Collections.unmodifiableList(red);
    }

    private static Pose2d offset(Pose2d face, double x, double y) {
      return face.transformBy(new Transform2d(x, y, Rotation2d.ZERO));
    }
  }

  public static class CoralStation {
    public static final Pose2d LEFT = inches(33.526, 291.176, 90 - 144.011);
    public static final Pose2d RIGHT = inches(33.526, 25.824, 144.011 - 90);
  }

  public static class Processor {
    public static final Pose2d CENTER_FACE = inches(235.726, 0, 90);
  }

  public static class Barge {
    public static final Translation2d FAR_CAGE =
        new Translation2d(Units.inchesToMeters(345.428), Units.inchesToMeters(286.779));
    public static final Translation2d MIDDLE_CAGE =
        new Translation2d(Units.inchesToMeters(345.428), Units.inchesToMeters(242.855));
    public static final Translation2d CLOSE_CAGE =
        new Translation2d(Units.inchesToMeters(345.428), Units.inchesToMeters(199.947));
  }

  private static Pose2d inches(double x, double y, double degrees) {
    return new Pose2d(
        Units.inchesToMeters(x), Units.inchesToMeters(y), Rotation2d.fromDegrees(degrees));
  }
}
