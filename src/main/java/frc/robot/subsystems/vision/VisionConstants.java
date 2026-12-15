package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

public class VisionConstants {
  public static AprilTagFieldLayout aprilTagLayout =
      AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

  // Camera names (must match PhotonVision UI names)
  public static String rightCameraName = "right";
  public static String leftCameraName = "left";
  public static String backLeftCameraName = "backLeft";
  public static String backRightCameraName = "backRight";

  // Robot-to-camera transforms
  public static Transform3d rightCameraTransform =
      new Transform3d(
          new Translation3d(
              Units.inchesToMeters(-11.5),
              Units.inchesToMeters(-13.5),
              Units.inchesToMeters(9.5)),
          new Rotation3d(0.0, 0.0, Units.degreesToRadians(290.0)));

  public static Transform3d leftCameraTransform =
      new Transform3d(
          new Translation3d(
              Units.inchesToMeters(-11.5),
              Units.inchesToMeters(13.5),
              Units.inchesToMeters(9.5)),
          new Rotation3d(0.0, 0.0, Units.degreesToRadians(70.0)));

  public static Transform3d backLeftCameraTransform =
      new Transform3d(
          new Translation3d(
              Units.inchesToMeters(-12.0),
              Units.inchesToMeters(10.75),
              Units.inchesToMeters(9.5)),
          new Rotation3d(0.0, 0.0, Units.degreesToRadians(230.0)));

  public static Transform3d backRightCameraTransform =
      new Transform3d(
          new Translation3d(
              Units.inchesToMeters(-12.0),
              Units.inchesToMeters(-10.75),
              Units.inchesToMeters(9.5)),
          new Rotation3d(0.0, 0.0, Units.degreesToRadians(130.0)));

  // Basic filtering thresholds
  public static double maxAmbiguity = 0.3;
  public static double maxZError = 0.75;
  
  // Standard deviation baselines (meters and radians) for 1 meter distance and 1 tag
  public static double linearStdDevBaseline = 0.02;
  public static double angularStdDevBaseline = 0.06;
  public static double angularStdDevMegatag2Factor = Double.POSITIVE_INFINITY; // No rotation data available
   static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve

  // Per-camera std dev multipliers (must match camera count = 4)
  public static double[] cameraStdDevFactors = new double[] {1.0, 1.0, 1.0, 1.0};
}

