package frc.robot.vision;

import java.util.List;

/** Every vision limit in one place. The limits are starting points to tune on the robot. */
public final class VisionConstants {
  private VisionConstants() {}

  /**
   * @param name the camera's NetworkTables name: "limelight-" plus the name set in its web page
   * @param trust multiplies the expected error, so smaller means more trusted
   */
  public record CameraConfig(String name, double trust) {}

  // TODO: match these to the names set on the real cameras.
  public static final List<CameraConfig> CAMERAS =
      List.of(new CameraConfig("limelight-front", 0.5), new CameraConfig("limelight-back", 0.5));

  // Step 3
  public static final double MAX_YAW_RATE_RAD_PER_SEC = 2.0;

  // Step 4
  public static final double MAX_DISTANCE_ONE_TAG_METERS = 4.0;
  public static final double MAX_DISTANCE_MULTI_TAG_METERS = 6.0;

  // Step 5
  public static final double MAX_AMBIGUITY = 0.3;

  // Step 6
  public static final double MAX_HEIGHT_METERS = 0.8;
  public static final double FIELD_LENGTH_METERS = 16.54;
  public static final double FIELD_WIDTH_METERS = 8.07;

  // Step 7
  public static final double MAX_JUMP_METERS = 1.0;
  public static final int RECOVERY_READINGS = 5;
  public static final double RECOVERY_AGREEMENT_METERS = 0.3;
  /** A heading this far off also starts recovery, because MegaTag2 can't fix heading. */
  public static final double MAX_HEADING_ERROR_DEGREES = 10.0;
  public static final double RECOVERY_HEADING_AGREEMENT_DEGREES = 5.0;
  /** Recovery ends once the heading is this close. What's left stays, so it adds to aiming error. */
  public static final double RECOVERY_HEADING_DEGREES = 1.0;

  // Step 8
  public static final double BASELINE_ERROR_METERS = 0.04;
  public static final double BASELINE_HEADING_ERROR_RAD = 0.06;
  public static final double MEGATAG2_FACTOR = 0.5;
  /** Stands in for infinity: so large that the pose estimator ignores the value. */
  public static final double IGNORE_STD_DEV = 9_999_999;
}
