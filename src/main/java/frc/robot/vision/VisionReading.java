package frc.robot.vision;

import edu.wpi.first.math.geometry.Pose2d;

/**
 * One camera photo turned into a robot position.
 *
 * @param pose robot position with the origin at the blue corner
 * @param heightMeters how far above the floor the camera thinks the robot is
 * @param timestampSeconds when the photo was taken, in FPGA time
 * @param ambiguity the first tag's ambiguity (only meaningful with one tag), or NaN if missing
 */
public record VisionReading(
    Method method,
    Pose2d pose,
    double heightMeters,
    double timestampSeconds,
    int tagCount,
    double tagDistanceMeters,
    double ambiguity) {
  public enum Method {
    /** Works out heading from the tags. */
    MEGATAG1,
    /** Uses the heading we send it. */
    MEGATAG2
  }
}
