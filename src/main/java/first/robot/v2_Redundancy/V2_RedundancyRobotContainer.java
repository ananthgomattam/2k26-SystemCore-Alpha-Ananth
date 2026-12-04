package first.robot.v2_Redundancy;

import static org.wpilib.units.Units.Degrees;

import edu.wpi.team190.gompeilib.io.encoder.interfaces.AbsoluteEncoderIO;
import edu.wpi.team190.gompeilib.io.encoder.phoenix.AbsoluteEncoderIOCANcoder;
import edu.wpi.team190.gompeilib.io.encoder.phoenix.AbsoluteEncoderIOCANcoderSim;
import edu.wpi.team190.gompeilib.io.gyro.interfaces.GyroIO;
import edu.wpi.team190.gompeilib.io.gyro.phoenix.GyroIOPigeon2;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIO;
import edu.wpi.team190.gompeilib.io.motor.phoenix.MotorIOTalonFX;
import edu.wpi.team190.gompeilib.io.motor.sim.MotorIOSim;
import edu.wpi.team190.gompeilib.io.phoenix.PhoenixOdometryThread;
import edu.wpi.team190.gompeilib.io.physics.MechanismSim;
import edu.wpi.team190.gompeilib.robot.RobotContainer;
import edu.wpi.team190.gompeilib.robot.RobotMode;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.Arm;
import edu.wpi.team190.gompeilib.robot.mechanisms.extension.Extension;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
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
import first.robot.v2_Redundancy.subsystems.funnel.V2_RedundancyCoralSensorIO;
import first.robot.v2_Redundancy.subsystems.funnel.V2_RedundancyCoralSensorIODigital;
import first.robot.v2_Redundancy.subsystems.funnel.V2_RedundancyCoralSensorIOSim;
import first.robot.v2_Redundancy.subsystems.funnel.V2_RedundancyFunnel;
import first.robot.v2_Redundancy.subsystems.funnel.V2_RedundancyFunnelConstants;
import first.robot.v2_Redundancy.subsystems.intake.V2_RedundancyIntake;
import first.robot.v2_Redundancy.subsystems.intake.V2_RedundancyIntakeConstants;
import first.robot.v2_Redundancy.subsystems.manipulator.V2_RedundancyManipulator;
import first.robot.v2_Redundancy.subsystems.manipulator.V2_RedundancyManipulatorConstants;
import first.robot.v2_Redundancy.subsystems.manipulator.V2_RedundancyManipulatorConstants.ManipulatorArmState;
import org.wpilib.command3.button.CommandNiDsXboxController;
import org.wpilib.math.geometry.Rotation2d;

public class V2_RedundancyRobotContainer implements RobotContainer {

  private SwerveDrive drive;
  private V2_RedundancyElevator elevator;
  private V2_RedundancyFunnel funnel;
  private V2_RedundancyIntake intake;
  private V2_RedundancyManipulator manipulator;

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
          funnel =
              new V2_RedundancyFunnel(
                  MotorIOTalonFX.FACTORY,
                  new AbsoluteEncoderIOCANcoder(V2_RedundancyFunnelConstants.CLAP_DADDY_ENCODER),
                  new V2_RedundancyCoralSensorIODigital(),
                  MotorIOTalonFX.FACTORY);
          intake = new V2_RedundancyIntake(MotorIOTalonFX.FACTORY, MotorIOTalonFX.FACTORY);
          manipulator =
              new V2_RedundancyManipulator(MotorIOTalonFX.FACTORY, MotorIOTalonFX.FACTORY);
          break;
        case V2_Redundancy_SIM:
          MechanismSim clapDaddySim =
              Arm.simMechanism(V2_RedundancyFunnelConstants.CLAP_DADDY_CONSTANTS);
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
          funnel =
              new V2_RedundancyFunnel(
                  MotorIOSim.factory(clapDaddySim),
                  new AbsoluteEncoderIOCANcoderSim(
                      V2_RedundancyFunnelConstants.CLAP_DADDY_ENCODER.toBuilder()
                          .withMagnetOffset(Degrees.of(0))
                          .build(),
                      clapDaddySim,
                      1.0),
                  new V2_RedundancyCoralSensorIOSim(),
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(V2_RedundancyFunnelConstants.ROLLER_CONSTANTS)));
          intake =
              new V2_RedundancyIntake(
                  MotorIOSim.factory(
                      Extension.simMechanism(V2_RedundancyIntakeConstants.EXTENSION_CONSTANTS)),
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(V2_RedundancyIntakeConstants.ROLLER_CONSTANTS)));
          manipulator =
              new V2_RedundancyManipulator(
                  MotorIOSim.factory(
                      Arm.simMechanism(V2_RedundancyManipulatorConstants.ARM_CONSTANTS)),
                  MotorIOSim.factory(
                      GenericRoller.simMechanism(
                          V2_RedundancyManipulatorConstants.ROLLER_CONSTANTS)));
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
    if (funnel == null) {
      funnel =
          new V2_RedundancyFunnel(
              MotorIO.REPLAY_FACTORY,
              new AbsoluteEncoderIO() {},
              new V2_RedundancyCoralSensorIO() {},
              MotorIO.REPLAY_FACTORY);
    }
    if (intake == null) {
      intake = new V2_RedundancyIntake(MotorIO.REPLAY_FACTORY, MotorIO.REPLAY_FACTORY);
    }
    if (manipulator == null) {
      manipulator = new V2_RedundancyManipulator(MotorIO.REPLAY_FACTORY, MotorIO.REPLAY_FACTORY);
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

    driver.a().onTrue(manipulator.setArmState(ManipulatorArmState.STOW_UP));
    driver.b().onTrue(manipulator.setArmState(ManipulatorArmState.STOW_DOWN));
    driver.x().onTrue(manipulator.setHasAlgae(true));
    driver.y().onTrue(manipulator.zeroArm());
  }

  @Override
  public void robotPeriodic() {
    V2_RedundancyRobotState.periodic(drive.getRawGyroRotation(), drive.getModulePositions());
  }
}
