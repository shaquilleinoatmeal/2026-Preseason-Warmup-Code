package frc.robot.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.vision.VisionReading.Method;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

/**
 * Works out the step 8 baselines from readings taken while the robot is parked.
 *
 * <p>Without a known spot this only sees noise, so the baselines come out too small: a crooked mount
 * is wrong by the same amount every time.
 */
class CameraErrorCheck {
  /**
   * @param positionBaseline value for BASELINE_ERROR_METERS, or NaN with no readings
   * @param headingBaselineRad value for BASELINE_HEADING_ERROR_RAD, or NaN if not measured
   */
  record Result(int readings, Pose2d average, double positionBaseline, double headingBaselineRad) {}

  private final double cameraTrust;
  private final List<VisionReading> readings = new ArrayList<>();

  CameraErrorCheck(double cameraTrust) {
    this.cameraTrust = cameraTrust;
  }

  void add(VisionReading reading) {
    readings.add(reading);
  }

  /**
   * @param knownSpot where the robot really is, measured by hand
   */
  Result result(Optional<Pose2d> knownSpot) {
    if (readings.isEmpty()) {
      return new Result(0, Pose2d.kZero, Double.NaN, Double.NaN);
    }
    // Same rule as the filter: only MegaTag1 with 2+ tags measures heading.
    List<VisionReading> headings =
        readings.stream()
            .filter(r -> r.method() == Method.MEGATAG1 && r.tagCount() >= 2)
            .toList();
    Pose2d average = new Pose2d(averagePosition(), averageHeading(headings));
    Pose2d center = knownSpot.orElse(average);

    // Divide each error by the filter's scale, then take the root mean square.
    double positionSum = 0;
    for (VisionReading r : readings) {
      double error = r.pose().getTranslation().getDistance(center.getTranslation());
      positionSum += Math.pow(error / scale(r), 2) / 2; // split between x and y
    }
    double headingSum = 0;
    for (VisionReading r : headings) {
      double error = r.pose().getRotation().minus(center.getRotation()).getRadians();
      headingSum += Math.pow(error / scale(r), 2);
    }
    return new Result(
        readings.size(),
        average,
        Math.sqrt(positionSum / readings.size()),
        Math.sqrt(headingSum / headings.size())); // 0 / 0 is NaN
  }

  private double scale(VisionReading reading) {
    return VisionFilter.errorScale(reading, cameraTrust);
  }

  private Translation2d averagePosition() {
    return new Translation2d(
        readings.stream().mapToDouble(r -> r.pose().getX()).average().getAsDouble(),
        readings.stream().mapToDouble(r -> r.pose().getY()).average().getAsDouble());
  }

  private static Rotation2d averageHeading(List<VisionReading> headings) {
    if (headings.isEmpty()) {
      return Rotation2d.kZero;
    }
    // Averaging sin and cos keeps 179 and -179 degrees next to each other.
    return new Rotation2d(
        headings.stream().mapToDouble(r -> r.pose().getRotation().getCos()).sum(),
        headings.stream().mapToDouble(r -> r.pose().getRotation().getSin()).sum());
  }
}
