package first.robot.commands;

import java.util.function.Supplier;

import org.wpilib.command2.Command;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;

import first.robot.subsystems.drive.Drive;

public class SimpleDriveToPose extends Command {
  private final Drive drive;
  private final Supplier<Pose2d> targetPoseSupplier;
  // Translation controller drives distance error toward 0
  private final PIDController translationController = new PIDController(3.5, 0.3, 0.0);
  // Profiled PID for heading rotation
  private final ProfiledPIDController headingController =
      new ProfiledPIDController(
          4.5,
          0.3,
          0.0,
          new TrapezoidProfile.Constraints(
              Math.PI * 2, Math.PI * 4) // Max velocity (rad/s), max acceleration (rad/s^2)
          );

  // public SimpleDriveToPose(
  //     Drive drive, Supplier<Pose2d> targetPoseSupplier, double transTolerance) {
  //   this.drive = drive;
  //   this.targetPoseSupplier = targetPoseSupplier;
  //   // Continuous input wrapping prevents the robot from taking the long way around (e.g. 350
  // deg)
  //   headingController.enableContinuousInput(-Math.PI, Math.PI);
  //   translationController.setTolerance(transTolerance);
  //   headingController.setTolerance(Math.toRadians(2.0)); // 2 deg tolerance
  //   addRequirements(drive);
  // }
  /// ** if no tolerance specified: */
  public SimpleDriveToPose(Drive drive, Supplier<Pose2d> targetPoseSupplier) {
    this.drive = drive;
    this.targetPoseSupplier = targetPoseSupplier;
    // Continuous input wrapping prevents the robot from taking the long way around (e.g. 350 deg)
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    translationController.setTolerance(0.02); // 2 cm tolerance
    headingController.setTolerance(Math.toRadians(2.0)); // 2 deg tolerance
    addRequirements(drive);
  }
  /** Overload for a static target pose */
  public SimpleDriveToPose(Drive drive, Pose2d targetPose) {
    this(drive, () -> targetPose);
  }

  // public SimpleDriveToPose(Drive drive, Pose2d targetPose, double transTolerance) {
  //   this(drive, () -> targetPose, transTolerance);
  // }

  @Override
  public void initialize() {
    translationController.reset();
    headingController.reset(drive.getPose().getRotation().getRadians());
  }

  @Override
  public void execute() {
    Pose2d currentPose = drive.getPose();
    Pose2d targetPose = targetPoseSupplier.get();
    // 1. Calculate translation error vector and straight-line distance
    Translation2d translationError =
        targetPose.getTranslation().minus(currentPose.getTranslation());
    double distanceError = translationError.getNorm();
    // 2. Calculate linear velocity magnitude directed toward the target, clamped to physical limits
    // Distance error is positive, so calculate speed needed to close distance:
    double linearVelocityScalar = Math.abs(translationController.calculate(distanceError, 0.0));
    linearVelocityScalar =
        Math.clamp(linearVelocityScalar, 0.0, drive.getMaxLinearSpeedMetersPerSec() / 2);
    // 3. Convert scalar velocity to field-relative X and Y components
    double xVelocity = 0.0;
    double yVelocity = 0.0;
    if (distanceError > 0.01) { // Deadband to prevent jitter when close
      xVelocity = (translationError.getX() / distanceError) * linearVelocityScalar;
      yVelocity = (translationError.getY() / distanceError) * linearVelocityScalar;
    }
    // 4. Calculate angular velocity
    double angularVelocity =
        headingController.calculate(
            currentPose.getRotation().getRadians(), targetPose.getRotation().getRadians());
    // 5. Convert field-relative speeds to robot-relative speeds and send to drivetrain
    ChassisVelocities speeds =
        new ChassisVelocities(
            xVelocity, yVelocity, angularVelocity);
    drive.runVelocity(speeds.toRobotRelative(currentPose.getRotation()));
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
  }

  @Override
  public boolean isFinished() {
    return translationController.atSetpoint() && headingController.atSetpoint();
  }
}
