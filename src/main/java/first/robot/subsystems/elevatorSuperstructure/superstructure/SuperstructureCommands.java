package first.robot.subsystems.elevatorSuperstructure.superstructure;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.shape.Rectangle2d;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.util.*;

import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.elevatorSuperstructure.arm.ArmConstants;
import first.robot.subsystems.elevatorSuperstructure.elevator.ElevatorConstants;
import first.robot.subsystems.elevatorSuperstructure.wrist.WristConstants;
import first.robot.util.CustomConversions;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.Logger;

public class SuperstructureCommands {
  public static final List<Rectangle2d> collisionZones = new ArrayList<>();

  static {
    // TODO: add these from CAD! and add those values to the constants files
    // robot base + bumpers
    collisionZones.add(
      new Rectangle2d(
        // bottom left corner of rect
        new Translation2d(
          ((-(DriveConstants.chassisWidth / 2)) - DriveConstants.singleBumperWidth),
          DriveConstants.bumperZOffsetFromOrigin),
        // top right corner of rect
        new Translation2d(
          ((DriveConstants.chassisWidth / 2) + DriveConstants.singleBumperWidth),
          (DriveConstants.bumperZOffsetFromOrigin + DriveConstants.bumperHeight)
        )
      )
    );
    // elevator stage 1
    collisionZones.add(
      new Rectangle2d(
        // bottom left corner of rect
        new Translation2d(
          (ElevatorConstants.xOffsetFromOrigin - (ElevatorConstants.mechanismWidth / 2)),
          DriveConstants.bellypanHeightFromGround),
        // top right corner of rect
        new Translation2d(
          (ElevatorConstants.xOffsetFromOrigin + (ElevatorConstants.mechanismWidth / 2)),
          DriveConstants.bellypanHeightFromGround + ElevatorConstants.mechanismHeightStage1)
      )
    );
    // elevator stage 2
    Logger.recordOutput("Soup/Collisions/Bumper&ChassisZone/bottomLeft", new Pose2d(
          ((-(DriveConstants.chassisWidth / 2)) - DriveConstants.singleBumperWidth),
          DriveConstants.bumperZOffsetFromOrigin, new Rotation2d()));
    Logger.recordOutput("Soup/Collisions/Bumper&ChassisZone/topRight", new Pose2d(
          ((DriveConstants.chassisWidth / 2) + DriveConstants.singleBumperWidth),
          (DriveConstants.bumperZOffsetFromOrigin + DriveConstants.bumperHeight), new Rotation2d()));

    Logger.recordOutput("Soup/Collisions/ElevatorZone_Stage1/bottomLeft", new Pose2d(
          (ElevatorConstants.xOffsetFromOrigin - (ElevatorConstants.mechanismWidth / 2)),
          DriveConstants.bellypanHeightFromGround, new Rotation2d()));
    Logger.recordOutput("Soup/Collisions/ElevatorZone_Stage1/topRight", new Pose2d(
          (ElevatorConstants.xOffsetFromOrigin + (ElevatorConstants.mechanismWidth / 2)),
          DriveConstants.bellypanHeightFromGround + ElevatorConstants.mechanismHeightStage1, new Rotation2d()));
    // elevator top lip thingy
    // collisionZones.add(new Rectangle2d(null, null));
  }

  public static void simulateSuperstructure(double elevatorRots, double armRots, double wristRots) {
    // in meters
    double elevatorHeight = 
      elevatorRots * (2 * Math.PI * ElevatorConstants.mechanismPulleyRadius) / ElevatorConstants.gearRatio;

    // constructs elevator translation using x offset, current elevator height in air, & elevator height from ground
    Translation2d elevatorTranslation2d = 
      new Translation2d(ElevatorConstants.xOffsetFromOrigin, 
          elevatorHeight + DriveConstants.bellypanHeightFromGround + ElevatorConstants.zOffsetFromBellypan);

    Translation2d armTranslation2d = elevatorTranslation2d.plus(
      (new Translation2d(ArmConstants.mechanismLength,0))
      .rotateBy(new Rotation2d(UnitConversions.rotationsToRadians(armRots))));

    // also constructs the midpoints of the arm to make sure no part causes a collision
    Translation2d armMidpointTranslation2d = elevatorTranslation2d.plus(
      (new Translation2d(ArmConstants.mechanismLength * 0.5,0))
      .rotateBy(new Rotation2d(UnitConversions.rotationsToRadians(armRots))));

    // constructs flat line translation2d and rotates it by the wrist+arm rots to account for relativity
    Translation2d wristTranslation2d = armTranslation2d.plus(
      (new Translation2d(WristConstants.mechanismLength, 0))
      .rotateBy(new Rotation2d(UnitConversions.rotationsToRadians(wristRots + armRots))));
    
    // check every critical point against collision zones
    // TODO: if we need info about each specific mechanism and want to move them accordingly,
    // return based on each mechanism not an overall safe/not safe
    // TODO: if the gamepiece adds length to end effector, add that to the critical points
    // also i believe all the rot measurements are converted from motor to mechanism rots bc of the applied motor configs, but check
    Logger.recordOutput("Soup/Collisions/elevatorPoint", 
      new Pose2d(elevatorTranslation2d, new Rotation2d(Math.PI / 2)));
    Logger.recordOutput("Soup/Collisions/armPoint", 
      new Pose2d(armTranslation2d, new Rotation2d(UnitConversions.rotationsToRadians(armRots))));
    Logger.recordOutput("Soup/Collisions/armMidpoint", 
      new Pose2d(armMidpointTranslation2d, new Rotation2d(UnitConversions.rotationsToRadians(armRots))));
    Logger.recordOutput("Soup/Collisions/wristPoint", 
      new Pose2d(wristTranslation2d, new Rotation2d(UnitConversions.rotationsToRadians(wristRots + armRots))));

    // simulate stage2 of elevator zone if carriage is above certain rotations 
    if (elevatorRots > ElevatorConstants.firstStageRotations) {
      Logger.recordOutput("Soup/Collisions/ElevatorZone_Stage2/bottomLeft", new Pose2d(
          (ElevatorConstants.xOffsetFromOrigin - (ElevatorConstants.mechanismWidth / 2)),
          DriveConstants.bellypanHeightFromGround + ElevatorConstants.mechanismHeightStage1, new Rotation2d()));
      Logger.recordOutput("Soup/Collisions/ElevatorZone_Stage2/topRight", new Pose2d(
          (ElevatorConstants.xOffsetFromOrigin + (ElevatorConstants.mechanismWidth / 2)),
          DriveConstants.bellypanHeightFromGround + elevatorHeight, new Rotation2d()));
    }

  }
  /** calculates if any mechanisms will collide with collision zones using given rotation values 
   * and the 2d translations of the mechanisms
  */
  public static boolean isStateSafe(double elevatorRots, double armRots, double wristRots) {
    // in meters
    double elevatorHeight = CustomConversions.elevatorRotationsToMeters(elevatorRots);

    // constructs elevator translation using x offset, current elevator height in air, & elevator height from ground
    Translation2d elevatorTranslation2d = 
      new Translation2d(ElevatorConstants.xOffsetFromOrigin, 
          elevatorHeight + DriveConstants.bellypanHeightFromGround + ElevatorConstants.zOffsetFromBellypan);

    // constructs flat line translation2d and rotates it by the arm angle to match actual translation
    // and adds that to the elevator translation
    Translation2d armTranslation2d = elevatorTranslation2d.plus(
      (new Translation2d(ArmConstants.mechanismLength,0))
      .rotateBy(new Rotation2d(UnitConversions.rotationsToRadians(armRots))));

    // also constructs the midpoints of the arm to make sure no part causes a collision
    Translation2d armMidpointTranslation2d = elevatorTranslation2d.plus(
      (new Translation2d(ArmConstants.mechanismLength * 0.5,0))
      .rotateBy(new Rotation2d(UnitConversions.rotationsToRadians(armRots))));

    // constructs flat line translation2d and rotates it by the wrist+arm rots to account for relativity
    Translation2d wristTranslation2d = armTranslation2d.plus(
      (new Translation2d(WristConstants.mechanismLength, 0))
      .rotateBy(new Rotation2d(UnitConversions.rotationsToRadians(wristRots + armRots))));
    
    // check every critical point against collision zones
    // TODO: if we need info about each specific mechanism and want to move them accordingly,
    // return based on each mechanism not an overall safe/not safe
    // TODO: if the gamepiece adds length to end effector, add that to the critical points
    // also i believe all the rot measurements are converted from motor to mechanism rots bc of the applied motor configs, but check
    if (isPointSafe(armTranslation2d, elevatorHeight, "arm") &&
        isPointSafe(armMidpointTranslation2d, elevatorHeight, "armMid") &&
        isPointSafe(wristTranslation2d, elevatorHeight, "wrist")) {
        //===
        // if everything is good, return true
        return true;
    }
    // else,
    return false;
  }

  private static boolean isPointSafe(Translation2d mechanismPoint, double elevatorHeight, String name) {
    if (mechanismPoint.getY() < 0.03) {
            Logger.recordOutput("Soup/Collisions/"+name, false);
            return false;
      }
    // TODO: add in once we know the game extension limits
    // if (Math.abs(mechanismPoint.getX()) > Constants.MAX_EXTENSION_FROM_CENTER_METERS) {
    //     return false;
    // }
    // checks that point against each collision zone
    for (Rectangle2d zone : collisionZones) {
        if (zone.contains(mechanismPoint)) {
          Logger.recordOutput("Soup/Collisions/"+name, false);
          return false;
        }
    }
    // checks against the second stage of elevator if elevator is high enough
    if (elevatorHeight > ElevatorConstants.mechanismHeightStage1) {
      Rectangle2d elevatorStage2 = new Rectangle2d(
      new Translation2d((ElevatorConstants.xOffsetFromOrigin - (ElevatorConstants.mechanismWidth / 2)),
          DriveConstants.bellypanHeightFromGround + ElevatorConstants.mechanismHeightStage1), 
      new Translation2d((ElevatorConstants.xOffsetFromOrigin + (ElevatorConstants.mechanismWidth / 2)),
          DriveConstants.bellypanHeightFromGround + elevatorHeight));
      if (elevatorStage2.contains(mechanismPoint)) {
        Logger.recordOutput("Soup/Collisions/"+name, false);
        return false;
      }
    }
    Logger.recordOutput("Soup/Collisions/"+name, true);
    return true;
  }
}
