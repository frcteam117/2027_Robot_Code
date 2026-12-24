// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.robot.subsystems.vision;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public class VisionConstants {
  // AprilTag layout
  public static Field aprilTagLayout =
      Field.loadField(Fields.DEFAULT_FIELD);

  // Camera names, must match names configured on coprocessor
  public static String[] cameraNames = new String[] {"Jessie0", "Jessie1", "Jessie2"};

  public static final double fuelDiameter = 0.1500124; // in meters; in inches it's 5.906

  public static final double estimatedDistanceRatio = 1.1;
  public static final double estimatedDistanceOffset = 0.0; // m
  // Robot to camera transforms
  // (Not used by Limelight, configure in web UI instead)
  // in meters
  // FL=0, FR=1, BL=2
  // TODO: fix transform3d rotations? may be very wrong, specifically pitch :)
  public static Transform3d[] robotToCameras =
      new Transform3d[] {
        new Transform3d(0.292, 0.252, 0.220, new Rotation3d(0, Math.PI / 3, Math.toRadians(0))),
        new Transform3d(0.07, -0.19, 0.53, new Rotation3d(0, Math.PI / 2, -Math.PI / 2)),
        new Transform3d(
            -0.292,
            0.252,
            0.220,
            new Rotation3d(0, Math.PI / 4, Math.toRadians(135))) // green camera
      };

  // all are jessie0,1,2
  // 0,1=thriftiestcam, 2=thriftycam
  // TODO: verify these resolutions
  public static double[][] cameraResolutions = {
    {640, 480}, {800, 600}, {640, 480}
  }; // width, height in pixels;
  public static double[] cameraFocalLengths = new double[] {0.0021, 0.0021, 0.0041}; // in meters
  public static double[] cameraSensorDiameters = new double[] {0.014, 0.014, 0.014}; // in meters
  public static double[] camerVertFOVs =
      new double[] {
        Degrees.of(56).in(Radians), Degrees.of(56).in(Radians), Degrees.of(48).in(Radians)
      };
  public static double[] cameraHorFOVs =
      new double[] {
        Degrees.of(82).in(Radians), Degrees.of(82).in(Radians), Degrees.of(71).in(Radians)
      };
  // Basic filtering thresholds
  public static double maxAmbiguity = 0.3;
  public static double maxDetectionAmbiguity = 0.45;
  public static double maxZError = 0.75;

  // Standard deviation baselines, for 1 meter distance and 1 tag
  // (Adjusted automatically based on distance and # of tags)
  public static double linearStdDevBaseline = 0.02; // Meters
  public static double angularStdDevBaseline = 0.06; // Radians

  // Standard deviation multipliers for each camera
  // (Adjust to trust some cameras more than others)
  public static double[] cameraStdDevFactors =
      new double[] {
        1.0, // Camera 0
        1.0, // Camera 1
        1.0 // Camera 2
      };

  // Multipliers to apply for MegaTag 2 observations
  public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
  public static double angularStdDevMegatag2Factor =
      Double.POSITIVE_INFINITY; // No rotation data available
}
