// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.robot.subsystems.vision;


import java.util.ArrayList;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;

/** IO implementation for real PhotonVision hardware. */
public class VisionIOPhotonVision implements VisionIO {
  protected final PhotonCamera camera;
  protected final Transform3d robotToCamera;

  /**
   * Creates a new VisionIOPhotonVision.
   *
   * @param name The configured name of the camera.
   * @param robotToCamera The 3D position of the camera relative to the robot.
   */
  public VisionIOPhotonVision(String name, Transform3d robotToCamera) {
    camera = new PhotonCamera(name);
    this.robotToCamera = robotToCamera;
    camera.setFPSLimit(10);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs, int cameraIndex) {
    inputs.connected = camera.isConnected();

    // Read new camera observations
    Set<Short> tagIds = new HashSet<>();
    int numDetections = 0;
    List<PoseObservation> poseObservations = new LinkedList<>();
    // for object detection:
    List<TFLiteResult> results = new ArrayList<>();
    for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
      // Add pose observation
      if (result.multitagResult.isPresent()) { // Multitag result
        var multitagResult = result.multitagResult.get();

        // Calculate robot pose
        Transform3d fieldToCamera = multitagResult.estimatedPose.best;
        Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
        Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

        // Calculate average tag distance
        double totalTagDistance = 0.0;
        for (var target : result.targets) {
          totalTagDistance += target.bestCameraToTarget.getTranslation().getNorm();
        }

        // Add tag IDs
        tagIds.addAll(multitagResult.fiducialIDsUsed);

        // Add observation
        poseObservations.add(
            new PoseObservation(
                result.getTimestampSeconds(), // Timestamp
                robotPose, // 3D pose estimate
                multitagResult.estimatedPose.ambiguity, // Ambiguity
                multitagResult.fiducialIDsUsed.size(), // Tag count
                totalTagDistance / result.targets.size(), // Average tag distance
                PoseObservationType.PHOTONVISION)); // Observation type

      } else if (!result.targets.isEmpty()) { // Single tag result
        var target = result.targets.get(0);

        // Calculate robot pose
        var tagPose = VisionConstants.aprilTagLayout.getTagPose(target.fiducialId);
        if (tagPose.isPresent()) {
          Transform3d fieldToTarget =
              new Transform3d(tagPose.get().getTranslation(), tagPose.get().getRotation());
          Transform3d cameraToTarget = target.bestCameraToTarget;
          Transform3d fieldToCamera = fieldToTarget.plus(cameraToTarget.inverse());
          Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
          Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

          // Add tag ID
          tagIds.add((short) target.fiducialId);

          // Add observation
          poseObservations.add(
              new PoseObservation(
                  result.getTimestampSeconds(), // Timestamp
                  robotPose, // 3D pose estimate
                  target.poseAmbiguity, // Ambiguity
                  1, // Tag count
                  cameraToTarget.getTranslation().getNorm(), // Average tag distance
                  PoseObservationType.PHOTONVISION)); // Observation type
          inputs.latestTargetObservation =
              new TargetObservation(
                  Rotation2d.fromDegrees(result.getBestTarget().getYaw()),
                  Rotation2d.fromDegrees(result.getBestTarget().getPitch()));
        }
      }
      // else {
      List<PhotonTrackedTarget> targetList = result.getTargets();
      for (PhotonTrackedTarget target : targetList) {
        numDetections += 1;
        var rectCorners = target.getMinAreaRectCorners();
        double boxWidth = Math.abs(target.getMinAreaRectCorners().get(0).x - rectCorners.get(1).x);
        double boxHeight = Math.abs(target.getMinAreaRectCorners().get(0).y - rectCorners.get(2).y);
        double centerX = (target.getMinAreaRectCorners().get(0).x + rectCorners.get(1).x) / 2;
        double centerY = (target.getMinAreaRectCorners().get(0).y + rectCorners.get(2).y) / 2;
        // ===
        double fuelDiameter = VisionConstants.fuelDiameter;
        // double focalLength = VisionConstants.cameraFocalLengths[cameraIndex];
        double[] resolution = VisionConstants.cameraResolutions[cameraIndex];
        Transform3d robotToCamera = VisionConstants.robotToCameras[cameraIndex];
        double vertFOV = VisionConstants.camerVertFOVs[cameraIndex];
        double horFOV = VisionConstants.cameraHorFOVs[cameraIndex];
        //
        double frameWidth = resolution[0]; // in pixels
        double frameHeight = resolution[1]; // in pixels
        double forwardOffset;
        double pixelOffsetY = centerY - (frameHeight / 2);
        double fy = frameHeight / (2 * Math.tan(vertFOV / 2));
        double fx = frameWidth / (2 * Math.tan(horFOV / 2));
        double pixelOffsetX = centerX - (frameWidth / 2);
        //
        if (pixelOffsetY > 1e-3) {
          double deltaZ = robotToCamera.getZ() - (fuelDiameter / 2.0);
          forwardOffset = (deltaZ * fy) / pixelOffsetY;
        } else {
          // Object is at or above camera height (invalid ground distance)
          forwardOffset = Double.POSITIVE_INFINITY;
        }
        // double yawToFuel = Math.atan(pixelOffsetX / fx);
        double lateralOffset = forwardOffset * (pixelOffsetX / fx);

        Translation2d cameraToFuelUnrotated = new Translation2d(lateralOffset, forwardOffset);
        results.add(
            new TFLiteResult(
                target.getDetectedObjectConfidence(),
                target.getDetectedObjectClassID(),
                target.getPoseAmbiguity(),
                boxWidth,
                boxHeight,
                centerX,
                centerY,
                cameraToFuelUnrotated.getX(),
                cameraToFuelUnrotated.getY()
                // may add Z for other gamepieces not on floor
                ));
      }
    }

    // Save pose observations to inputs object
    inputs.poseObservations = new PoseObservation[poseObservations.size()];
    for (int i = 0; i < poseObservations.size(); i++) {
      inputs.poseObservations[i] = poseObservations.get(i);
    }
    inputs.detectionResults = new TFLiteResult[results.size()];
    for (int i = 0; i < results.size(); i++) {
      inputs.detectionResults[i] = results.get(i);
    }
    // Save tag IDs to inputs objects, save number of detections in total
    inputs.tagIds = new int[tagIds.size()];
    int i = 0;
    for (int id : tagIds) {
      inputs.tagIds[i++] = id;
    }
    inputs.numDetections = numDetections;
  }
  // }
}
