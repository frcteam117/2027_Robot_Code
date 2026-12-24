package first.robot.subsystems.vision;

import java.util.ArrayList;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.RobotController;

import first.robot.subsystems.vision.TrackedFuel.Fuel;
import first.robot.subsystems.vision.VisionIO.TFLiteResult;

public class TargetManager {

  private static Pose2d curRobotPose = new Pose2d();
  public TrackedFuel trackedFuel;

  // public static Pose2d exampleNAPose = null;

  public TargetManager() {
    trackedFuel = new TrackedFuel(new ArrayList<>());
  }

  public void updateWithResults(
      // TFLiteResult[] results0,
      TFLiteResult[] results1
      // TFLiteResult[] results2
      ) {
    trackedFuel.clearOutdatedFuel();
    updateTrackedPosesWithCameraResults(results1, 1);
  }

  public void updateTrackedPosesWithCameraResults(TFLiteResult[] results, int cameraIndex) {
    for (TFLiteResult result : results) {
      if (result.ambiguity() < VisionConstants.maxAmbiguity) {
        Translation2d cameraToFuel =
            new Translation2d(result.cameraToFuelX(), result.cameraToFuelY());

        Translation2d robotToFuel =
            cameraToFuel.minus(
                VisionConstants.robotToCameras[cameraIndex].getTranslation().toTranslation2d());

        // empty rotation 2d for now bc fuel orientation doesn't matter bc they're spheres
        Pose2d fuelPose2d =
            curRobotPose.plus((new Transform2d(robotToFuel, new Rotation2d())).inverse());

        // makes sure no components of the pose are null
        // and makes sure the poses are within the field perimeters (commented out rn)
        boolean isValid =
            !Double.isNaN(fuelPose2d.getX())
                && !Double.isNaN(fuelPose2d.getY())
                && !Double.isNaN(fuelPose2d.getRotation().getRadians());
        // && fuelPose2d.getX() >= 0
        // && fuelPose2d.getY() >= 0
        // && fuelPose2d.getX() <= VisionConstants.aprilTagLayout.getFieldLength()
        // && fuelPose2d.getY() <= VisionConstants.aprilTagLayout.getFieldWidth();

        // test latency for this because it is a lot of looping per loop
        // may need a better memory allocation and searching strategy if it is too slow.
        if (isValid) {
          trackedFuel.updateOneFuelPositionWithTime(fuelPose2d, RobotController.getTime());
        }
      }
    }
  }

  public TrackedFuel getTrackedFuel() {
    return trackedFuel;
  }

  // also may want to add one that returns the closest accounting for rotation time?
  // because that will be important for autoalign
  public Double getClosestFuelID() {
    var allFuel = trackedFuel.getFuel();
    if (allFuel.size() > 0) {
      Fuel closest = allFuel.get(0);
      for (Fuel fuel : trackedFuel.getFuel()) {
        // if pose is closer to robot than current closest, set closest to that pose
        // this logic is kinda messy but it works
        Pose2d pose = fuel.lastSeenPose;
        if (closest == null
            || (closest.lastSeenPose.getTranslation().getDistance(curRobotPose.getTranslation())
                > pose.getTranslation().getDistance(curRobotPose.getTranslation()))) {
          if (pose != null) {
            Logger.recordOutput("TargetManager/ClosestFuel/ID", fuel.id);
            closest = fuel;
          }
        }
      }
      return closest.id;
    } else {
      return null;
    }
  }

  public static Pose2d getStoredRobotPose() {
    return curRobotPose;
  }

  public void updateTargetManagerRobotPose(Pose2d robotPose) {
    curRobotPose = robotPose;
  }
}
