// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.robot;

// import com.pathplanner.lib.auto.AutoBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.XboxController;

import java.nio.channels.SelectableChannel;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.command2.button.CommandGenericHID;
import org.wpilib.command2.sysid.SysIdRoutine;
import first.robot.commands.DriveCommands;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.can_range.RangeIO;
import first.robot.subsystems.can_range.RangeIOCanRange;
import first.robot.subsystems.can_range.RangeSubsystem;
import first.robot.subsystems.claw.ClawIO;
import first.robot.subsystems.claw.ClawIOSim;
import first.robot.subsystems.claw.ClawIOTalonFX;
import first.robot.subsystems.claw.ClawSubsystem;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.GyroIO;
import first.robot.subsystems.drive.GyroIOPigeon2;
import first.robot.subsystems.drive.ModuleIO;
import first.robot.subsystems.drive.ModuleIOSim;
import first.robot.subsystems.drive.ModuleIOTalonFX;
import first.robot.subsystems.elevatorSuperstructure.arm.ArmConstants;
import first.robot.subsystems.elevatorSuperstructure.arm.ArmIO;
import first.robot.subsystems.elevatorSuperstructure.arm.ArmIOSim;
import first.robot.subsystems.elevatorSuperstructure.arm.ArmIOTalonFX;
import first.robot.subsystems.elevatorSuperstructure.elevator.ElevatorConstants;
import first.robot.subsystems.elevatorSuperstructure.elevator.ElevatorIO;
import first.robot.subsystems.elevatorSuperstructure.elevator.ElevatorIOSim;
import first.robot.subsystems.elevatorSuperstructure.elevator.ElevatorIOTalonFX;
import first.robot.subsystems.elevatorSuperstructure.superstructure.SuperstructureSubsystem;
import first.robot.subsystems.elevatorSuperstructure.wrist.WristConstants;
import first.robot.subsystems.elevatorSuperstructure.wrist.WristIO;
import first.robot.subsystems.elevatorSuperstructure.wrist.WristIOSim;
import first.robot.subsystems.elevatorSuperstructure.wrist.WristIOTalonFX;
import first.robot.subsystems.indexer.IndexerCommands;
import first.robot.subsystems.indexer.IndexerIO;
import first.robot.subsystems.indexer.IndexerIOReal;
import first.robot.subsystems.indexer.IndexerIOSim;
import first.robot.subsystems.indexer.IndexerSubsystem;
import first.robot.subsystems.vision.TargetManager;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIO;
import first.robot.subsystems.vision.VisionIOPhotonVision;
import first.robot.subsystems.vision.VisionIOPhotonVisionSim;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // for var loading:
  private final ElevatorConstants elevatorConstants = new ElevatorConstants();
  private final ArmConstants armConstants = new ArmConstants();
  private final WristConstants wristConstants = new WristConstants();

private final TargetManager targetManager;
  // Subsystems
  private final Drive drive;
  private final Vision vision;
  
  private final RangeSubsystem range;
  private final IndexerSubsystem indexer;
//   private final SuperstructureSubsystem soup;
//   private final ClawSubsystem claw;

  // Controller
  private final CommandGamepad controller = new CommandGamepad(0);

  // Dashboard inputs
//   private final Selectable<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    targetManager = new TargetManager();
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                targetManager::updateTargetManagerRobotPose,
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        vision =
            new Vision(
                targetManager,
                drive::addVisionMeasurement,
                new VisionIOPhotonVision(
                    VisionConstants.cameraNames[0], VisionConstants.robotToCameras[0]),
                new VisionIOPhotonVision(
                    VisionConstants.cameraNames[1], VisionConstants.robotToCameras[1]),
                new VisionIOPhotonVision(
                    VisionConstants.cameraNames[2], VisionConstants.robotToCameras[2])
                    );

        range = new RangeSubsystem(new RangeIOCanRange());
        // claw = new ClawSubsystem(new ClawIOTalonFX());
        // soup =
        //     new SuperstructureSubsystem(
        //         new ElevatorIOTalonFX(), 
        //         new ArmIOTalonFX(), new WristIOTalonFX()
        //     );
        // The ModuleIOTalonFXS implementation provides an example implementation for
        // TalonFXS controller connected to a CANdi with a PWM encoder. The
        // implementations
        // of ModuleIOTalonFX, ModuleIOTalonFXS, and ModuleIOSpark (from the Spark
        // swerve
        // template) can be freely intermixed to support alternative hardware
        // arrangements.
        // Please see the AdvantageKit template documentation for more information:
        // https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template#custom-module-implementations
        //
        // drive =
        // new Drive(
        // new GyroIOPigeon2(),
        // new ModuleIOTalonFXS(TunerConstants.FrontLeft),
        // new ModuleIOTalonFXS(TunerConstants.FrontRight),
        // new ModuleIOTalonFXS(TunerConstants.BackLeft),
        // new ModuleIOTalonFXS(TunerConstants.BackRight));
        indexer = new IndexerSubsystem(new IndexerIOReal());
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                targetManager::updateTargetManagerRobotPose,
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        vision =
            new Vision(
                targetManager,
                drive::addVisionMeasurement,
                new VisionIOPhotonVision(
                    VisionConstants.cameraNames[0], VisionConstants.robotToCameras[0]),
                new VisionIOPhotonVision(
                    VisionConstants.cameraNames[1], VisionConstants.robotToCameras[1]),
                new VisionIOPhotonVision(
                    VisionConstants.cameraNames[2], VisionConstants.robotToCameras[2])
                );
        range = null;

        // claw = new ClawSubsystem(new ClawIOSim());
        // soup = new SuperstructureSubsystem(
        //     new ElevatorIOSim(), new ArmIOSim(), new WristIOSim());

        // TODO: vvv implement real sim IO
        // elevator =
        //     new ElevatorSubsystem(
        //         new ElevatorIOSim()); // new ElevatorSubsystem(new ElevatorIOSim());

        indexer = new IndexerSubsystem(new IndexerIOSim());

        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                targetManager::updateTargetManagerRobotPose,
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        vision = new Vision(
            targetManager,
            drive::addVisionMeasurement, 
            new VisionIO[] {});

        range = new RangeSubsystem(new RangeIO() {});
        // claw = new ClawSubsystem(new ClawIO() {});
    //     soup = new SuperstructureSubsystem(new ElevatorIO() {}
    //     // , new ArmIO() {}, new WristIO() {}
    // );

        indexer = new IndexerSubsystem(new IndexerIO() {});

        break;
    }
    //
    // autoChooser = AutoBuilder.buildAutoChooser();

    // Set up SysId routines
    // autoChooser.add(
    //     "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    // autoChooser.add(
    //     "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    // autoChooser.add(
    //     "Drive SysId (Quasistatic Forward)",
    //     drive.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
    // autoChooser.add(
    //     "Drive SysId (Quasistatic Reverse)",
    //     drive.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
    // autoChooser.add(
    //     "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
    // autoChooser.add(
    //     "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.REVERSE));

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * org.wpilib.driverstation.Joystick} or {@link XboxController}), and then passing it to a {@link
   * org.wpilib.command2.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));
    // claw.setDefaultCommand(claw.stop(claw));
    // soup.setDefaultCommand(soup.RunSoupPositions(soup));

    // Lock to 0° when A button is held
    controller
        .faceUp()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> Rotation2d.ZERO));

    controller
        .faceLeft()
        .onTrue(
            DriveCommands.driveToClosestFuel(
                drive,
                (() ->
                    targetManager
                        .getTrackedFuel()
                        .getFuelPoseFromID(targetManager.getClosestFuelID()))));
    // Switch to X pattern when X button is pressed
    //controller.leftBumper().onTrue(Commands.runOnce(drive::stopWithX, drive));
    
    indexer.setDefaultCommand(IndexerCommands.stop(indexer));
    controller.button(1).whileTrue(IndexerCommands.runForwardSlow(indexer));

    // Reset gyro to 0° when B button is pressed
    controller
        .faceRight()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.ZERO)),
                    drive)
                .ignoringDisable(true));

    // controller.dpadLeft().whileTrue(claw.runForward(claw));

    // controller.button(0).whileTrue(soup.RequestRaiseElevator(soup));
    // controller.button(1).whileTrue(soup.RequestLowerElevator(soup));
    // //
    // controller.button(2).whileTrue(soup.RequestRaiseArm(soup));
    // controller.button(3).whileTrue(soup.RequestLowerArm(soup));

    // controller.button(4).whileTrue(soup.RequestRaiseWrist(soup));
    // controller.button(5).whileTrue(soup.RequestLowerWrist(soup));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
//   public Command getAutonomousCommand() {
//     return autoChooser.getSelected();
//   }
}
