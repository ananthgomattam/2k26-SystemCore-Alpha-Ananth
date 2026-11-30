package first.robot.v2_Redundancy;

import edu.wpi.team190.gompeilib.io.gyro.interfaces.GyroIO;
import edu.wpi.team190.gompeilib.io.gyro.phoenix.GyroIOPigeon2;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIO;
import edu.wpi.team190.gompeilib.io.motor.phoenix.MotorIOTalonFX;
import edu.wpi.team190.gompeilib.io.motor.sim.MotorIOSim;
import edu.wpi.team190.gompeilib.io.phoenix.PhoenixOdometryThread;
import edu.wpi.team190.gompeilib.robot.RobotContainer;
import edu.wpi.team190.gompeilib.robot.RobotMode;
import edu.wpi.team190.gompeilib.robot.mechanisms.extension.Extension;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveModuleHardware;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.DriveSticks;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.SwerveDriveCommands;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.phoenix.SwerveModuleHardwareTalonFX;
import first.robot.Constants;
import first.robot.RobotConfig;
import first.robot.util.AllianceFlipUtil;
import first.robot.v2_Redundancy.subsystems.elevator.V2_RedundancyElevator;
import first.robot.v2_Redundancy.subsystems.elevator.V2_RedundancyElevatorConstants;
import first.robot.v2_Redundancy.subsystems.elevator.V2_RedundancyElevatorConstants.ElevatorState;
import org.wpilib.command3.button.CommandNiDsXboxController;
import org.wpilib.math.geometry.Rotation2d;

public class V2_RedundancyRobotContainer implements RobotContainer {

  private SwerveDrive drive;
  private V2_RedundancyElevator elevator;
  private final CommandNiDsXboxController driver = new CommandNiDsXboxController(0);

  public V2_RedundancyRobotContainer() {
    if (Constants.getMode() != RobotMode.REPLAY) {
      switch (RobotConfig.ROBOT) {
        case V2_Redundancy:
          PhoenixOdometryThread odometryThread =
              PhoenixOdometryThread.getInstance(V2_RedundancyConstants.DRIVE_CONSTANTS);
          drive =
              new SwerveDrive(
                  V2_RedundancyConstants.DRIVE_CONSTANTS,
                  new GyroIOPigeon2(
                      V2_RedundancyConstants.DRIVE_CONSTANTS.gyroConfig(),
                      odometryThread,
                      timestamp -> {}),
                  SwerveModuleHardwareTalonFX.create(
                      V2_RedundancyConstants.DRIVE_CONFIG.frontLeft(), odometryThread),
                  SwerveModuleHardwareTalonFX.create(
                      V2_RedundancyConstants.DRIVE_CONFIG.frontRight(), odometryThread),
                  SwerveModuleHardwareTalonFX.create(
                      V2_RedundancyConstants.DRIVE_CONFIG.backLeft(), odometryThread),
                  SwerveModuleHardwareTalonFX.create(
                      V2_RedundancyConstants.DRIVE_CONFIG.backRight(), odometryThread),
                  V2_RedundancyRobotState::getGlobalPose,
                  V2_RedundancyRobotState::resetPose);
          elevator = new V2_RedundancyElevator(MotorIOTalonFX.FACTORY);
          break;
        case V2_Redundancy_SIM:
          drive =
              new SwerveDrive(
                  V2_RedundancyConstants.DRIVE_CONSTANTS,
                  new GyroIO() {},
                  SwerveModuleHardware.sim(
                      V2_RedundancyConstants.DRIVE_CONFIG.frontLeft(),
                      V2_RedundancyConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V2_RedundancyConstants.DRIVE_CONFIG.frontRight(),
                      V2_RedundancyConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V2_RedundancyConstants.DRIVE_CONFIG.backLeft(),
                      V2_RedundancyConstants.DRIVE_CONFIG),
                  SwerveModuleHardware.sim(
                      V2_RedundancyConstants.DRIVE_CONFIG.backRight(),
                      V2_RedundancyConstants.DRIVE_CONFIG),
                  V2_RedundancyRobotState::getGlobalPose,
                  V2_RedundancyRobotState::resetPose);
          elevator =
              new V2_RedundancyElevator(
                  MotorIOSim.factory(
                      Extension.simMechanism(V2_RedundancyElevatorConstants.ELEVATOR_CONSTANTS)));
          break;
        default:
          break;
      }
    }

    if (drive == null) {
      drive =
          new SwerveDrive(
              V2_RedundancyConstants.DRIVE_CONSTANTS,
              new GyroIO() {},
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              SwerveModuleHardware.REPLAY,
              V2_RedundancyRobotState::getGlobalPose,
              V2_RedundancyRobotState::resetPose);
    }
    if (elevator == null) {
      elevator = new V2_RedundancyElevator(MotorIO.REPLAY_FACTORY);
    }

    configureButtonBindings();
  }

  private void configureButtonBindings() {
    drive.setDefaultCommand(
        SwerveDriveCommands.joystickDrive(
                drive,
                V2_RedundancyConstants.DRIVE_CONSTANTS,
                new DriveSticks(
                    () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX()),
                V2_RedundancyRobotState::getHeading)
            .withDriverPerspective(() -> AllianceFlipUtil.apply(Rotation2d.ZERO))
            .named("Drive: Joystick Drive"));

    driver.a().onTrue(elevator.setElevatorState(ElevatorState.L4));
    driver.b().onTrue(elevator.setElevatorState(ElevatorState.STOW));
    driver.x().onTrue(elevator.setElevatorState(ElevatorState.L2));
    driver.y().onTrue(elevator.zeroElevator());
  }

  @Override
  public void robotPeriodic() {
    V2_RedundancyRobotState.periodic(drive.getRawGyroRotation(), drive.getModulePositions());
  }
}
