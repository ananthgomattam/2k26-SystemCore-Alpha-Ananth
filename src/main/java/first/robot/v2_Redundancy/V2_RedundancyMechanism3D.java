package first.robot.v2_Redundancy;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import first.robot.v2_Redundancy.subsystems.manipulator.V2_RedundancyManipulatorConstants;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

public class V2_RedundancyMechanism3D {
  private static final double STAGE_MIN_HEIGHT = 0.095250;
  private static final double STAGE_MAX_HEIGHT = 0.8509;
  private static final double CARRIAGE_MIN_HEIGHT = 0.120650;
  private static final double CARRIAGE_MAX_HEIGHT = 0.822325;

  private static final Pose3d BASE_STAGE_POSE =
      new Pose3d(0.088900, 0, STAGE_MIN_HEIGHT, Rotation3d.ZERO);
  private static final Pose3d BASE_CARRIAGE_POSE =
      new Pose3d(0.088900, 0, CARRIAGE_MIN_HEIGHT, Rotation3d.ZERO);
  private static final Pose3d BASE_FUNNEL_LEFT_POSE =
      new Pose3d(
          0.009102,
          -0.104775,
          0.603223,
          new Rotation3d(Degrees.zero(), Degrees.zero(), Degrees.of(-57.687084)));
  private static final Pose3d BASE_FUNNEL_RIGHT_POSE =
      new Pose3d(
          0.009102,
          0.104775,
          0.603223,
          new Rotation3d(Degrees.zero(), Degrees.zero(), Degrees.of(57.687084)));
  private static final Pose3d BASE_ARM_POSE = new Pose3d(-0.135838, 0, 0.688074, Rotation3d.ZERO);
  private static final Pose3d BASE_INTAKE_POSE = Pose3d.ZERO;

  public static Pose3d[] getPoses(
      Distance elevatorPosition, Angle clapDaddyAngle, Angle armAngle, Distance intakePosition) {
    double extension =
        Math.max(
            CARRIAGE_MIN_HEIGHT,
            Math.min(elevatorPosition.in(Meters), STAGE_MAX_HEIGHT + CARRIAGE_MAX_HEIGHT));

    double stageHeight = STAGE_MIN_HEIGHT;
    double carriageHeight = extension;
    if (extension > STAGE_MAX_HEIGHT) {
      double remaining = extension - CARRIAGE_MAX_HEIGHT;
      stageHeight = STAGE_MIN_HEIGHT + remaining;
      carriageHeight = CARRIAGE_MAX_HEIGHT + remaining;
    }
    double carriageRise = carriageHeight - CARRIAGE_MIN_HEIGHT;

    Pose3d stagePose =
        BASE_STAGE_POSE.transformBy(
            new Transform3d(0, 0, stageHeight - STAGE_MIN_HEIGHT, Rotation3d.ZERO));
    Pose3d carriagePose =
        BASE_CARRIAGE_POSE.transformBy(new Transform3d(0, 0, carriageRise, Rotation3d.ZERO));

    Pose3d funnelLeftPose =
        BASE_FUNNEL_LEFT_POSE
            .transformBy(
                new Transform3d(
                    new Translation3d(),
                    new Rotation3d(Degrees.of(23.0), Degrees.of(-15.0), Degrees.zero())))
            .transformBy(
                new Transform3d(
                    new Translation3d(),
                    new Rotation3d(Degrees.zero(), Degrees.zero(), clapDaddyAngle)));
    Pose3d funnelRightPose =
        BASE_FUNNEL_RIGHT_POSE
            .transformBy(
                new Transform3d(
                    new Translation3d(),
                    new Rotation3d(Degrees.of(-23.0), Degrees.of(-15.0), Degrees.zero())))
            .transformBy(
                new Transform3d(
                    new Translation3d(),
                    new Rotation3d(Degrees.zero(), Degrees.zero(), clapDaddyAngle.unaryMinus())));

    Angle armFromStow =
        armAngle.minus(V2_RedundancyManipulatorConstants.ARM_CONSTANTS.armParameters.minAngle());
    Pose3d armPose =
        BASE_ARM_POSE.transformBy(
            new Transform3d(
                0, 0, carriageRise, new Rotation3d(Radians.zero(), armFromStow, Radians.zero())));

    Pose3d intakePose =
        BASE_INTAKE_POSE.transformBy(
            new Transform3d(-intakePosition.in(Meters), 0, 0, Rotation3d.ZERO));

    return new Pose3d[] {
      stagePose, carriagePose, funnelLeftPose, funnelRightPose, armPose, intakePose
    };
  }
}
