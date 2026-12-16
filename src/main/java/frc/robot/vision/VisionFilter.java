package frc.robot.vision;

import static frc.robot.vision.VisionConstants.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.vision.VisionReading.Method;
import java.util.ArrayDeque;
import java.util.Deque;
import java.util.Optional;

/**
 * Decides whether to use each reading from one camera, and how much to trust it.
 *
 * <p>Position comes from MegaTag2 and heading from the Pigeon. MegaTag1 only helps in two cases, and
 * never repeats what MegaTag2 gives, so a photo doesn't count twice:
 *
 * <ul>
 *   <li>Disabled: it gives the Pigeon its starting heading, which a gyro can't know by itself.
 *   <li>Enabled: if the position or heading estimate looks wrong, it takes over until they agree
 *       again, because MegaTag2 repeats any heading error.
 * </ul>
 */
public class VisionFilter {
  public enum Outcome {
    ACCEPTED,
    VISION_OFF,
    NO_TAGS,
    BAD_DISTANCE,
    SPINNING,
    TOO_FAR,
    AMBIGUOUS,
    OFF_FIELD,
    NO_ESTIMATE,
    JUMPED,
    /** The position fits, but MegaTag1 disagrees with our heading. */
    HEADING_OFF,
    /** Not a bad reading: the other MegaTag method is in use right now. */
    OTHER_METHOD
  }

  /**
   * @param stdDevs expected error as [x, y, heading] in meters and radians; null unless accepted
   */
  public record Result(Outcome outcome, Matrix<N3, N1> stdDevs) {}

  /**
   * @param yawRateRadPerSec how fast the robot was turning when the photo was taken
   * @param estimateAtPhoto where the robot thought it was when the photo was taken
   */
  public record RobotStatus(
      boolean visionEnabled,
      boolean robotEnabled,
      double yawRateRadPerSec,
      Optional<Pose2d> estimateAtPhoto) {}

  private final double cameraTrust;

  /** Vision minus estimate. */
  private record Offset(Translation2d position, Rotation2d heading) {
    boolean agreesWith(Offset other) {
      return position.getDistance(other.position) <= RECOVERY_AGREEMENT_METERS
          && Math.abs(heading.minus(other.heading).getDegrees())
              <= RECOVERY_HEADING_AGREEMENT_DEGREES;
    }
  }

  /** The latest MegaTag1 readings in a row that disagreed with the estimate. */
  private final Deque<Offset> offsets = new ArrayDeque<>();

  private boolean recovering = false;

  public VisionFilter(double cameraTrust) {
    this.cameraTrust = cameraTrust;
  }

  public Result process(VisionReading reading, RobotStatus status) {
    Outcome outcome = check(reading, status);
    return new Result(outcome, outcome == Outcome.ACCEPTED ? expectedError(reading, status) : null);
  }

  private Outcome check(VisionReading reading, RobotStatus status) {
    boolean megaTag1 = reading.method() == Method.MEGATAG1;

    if (!status.robotEnabled()) {
      offsets.clear();
      recovering = false;
    }

    Outcome problem = findProblem(reading, status);
    if (problem != null) {
      if (megaTag1) {
        offsets.clear();
      }
      return problem;
    }

    // Step 7. Skipped while disabled, so the cameras can set the starting position.
    if (!status.robotEnabled()) {
      return megaTag1 && reading.tagCount() < 2 ? Outcome.OTHER_METHOD : Outcome.ACCEPTED;
    }
    if (status.estimateAtPhoto().isEmpty()) {
      return Outcome.NO_ESTIMATE;
    }
    Pose2d estimate = status.estimateAtPhoto().get();
    var offset =
        new Offset(
            reading.pose().getTranslation().minus(estimate.getTranslation()),
            reading.pose().getRotation().minus(estimate.getRotation()));
    boolean jumped = offset.position().getNorm() > MAX_JUMP_METERS;

    if (megaTag1) {
      return checkForRecovery(reading, offset, jumped);
    }
    if (recovering) {
      return Outcome.OTHER_METHOD;
    }
    return jumped ? Outcome.JUMPED : Outcome.ACCEPTED;
  }

  /** Steps 1-6. Comparisons are written so that NaN is rejected. */
  private static Outcome findProblem(VisionReading reading, RobotStatus status) {
    if (!status.visionEnabled()) {
      return Outcome.VISION_OFF;
    }
    if (reading.tagCount() < 1) {
      return Outcome.NO_TAGS;
    }
    if (!(reading.tagDistanceMeters() > 0)) {
      return Outcome.BAD_DISTANCE;
    }
    if (!(Math.abs(status.yawRateRadPerSec()) <= MAX_YAW_RATE_RAD_PER_SEC)) {
      return Outcome.SPINNING;
    }
    boolean oneTag = reading.tagCount() == 1;
    if (reading.tagDistanceMeters()
        > (oneTag ? MAX_DISTANCE_ONE_TAG_METERS : MAX_DISTANCE_MULTI_TAG_METERS)) {
      return Outcome.TOO_FAR;
    }
    if (oneTag && !(reading.ambiguity() <= MAX_AMBIGUITY)) {
      return Outcome.AMBIGUOUS;
    }
    double x = reading.pose().getX();
    double y = reading.pose().getY();
    boolean possible =
        Math.abs(reading.heightMeters()) <= MAX_HEIGHT_METERS
            && x >= 0
            && x <= FIELD_LENGTH_METERS
            && y >= 0
            && y <= FIELD_WIDTH_METERS;
    return possible ? null : Outcome.OFF_FIELD;
  }

  /** Watches MegaTag1 while enabled: a steady offset means the estimate is wrong, not the camera. */
  private Outcome checkForRecovery(VisionReading reading, Offset offset, boolean jumped) {
    if (reading.tagCount() < 2) { // one tag isn't enough evidence either way
      offsets.clear();
      return jumped ? Outcome.JUMPED : Outcome.OTHER_METHOD;
    }
    double headingError = Math.abs(offset.heading().getDegrees());

    if (recovering) {
      recovering = jumped || headingError > RECOVERY_HEADING_DEGREES;
      return recovering ? Outcome.ACCEPTED : Outcome.OTHER_METHOD;
    }
    if (!jumped && headingError <= MAX_HEADING_ERROR_DEGREES) {
      offsets.clear();
      return Outcome.OTHER_METHOD;
    }
    offsets.addLast(offset);
    if (offsets.size() > RECOVERY_READINGS) {
      offsets.removeFirst();
    }
    if (offsets.size() == RECOVERY_READINGS && offsetsAgree()) {
      offsets.clear();
      recovering = true;
      return Outcome.ACCEPTED;
    }
    return jumped ? Outcome.JUMPED : Outcome.HEADING_OFF;
  }

  private boolean offsetsAgree() {
    return offsets.stream().allMatch(a -> offsets.stream().allMatch(a::agreesWith));
  }

  /** Step 8. */
  private Matrix<N3, N1> expectedError(VisionReading reading, RobotStatus status) {
    boolean megaTag2 = reading.method() == Method.MEGATAG2;
    double scale = errorScale(reading, cameraTrust);
    boolean headingOnly = !megaTag2 && !status.robotEnabled();
    double position = headingOnly ? IGNORE_STD_DEV : BASELINE_ERROR_METERS * scale;
    // MegaTag2 only repeats our heading, and the gyro usually beats a single tag.
    double heading =
        megaTag2 || reading.tagCount() < 2 ? IGNORE_STD_DEV : BASELINE_HEADING_ERROR_RAD * scale;
    return VecBuilder.fill(position, position, heading);
  }

  /** The part of step 8 that multiplies the baseline error. */
  static double errorScale(VisionReading reading, double cameraTrust) {
    double distance = reading.tagDistanceMeters();
    double methodFactor = reading.method() == Method.MEGATAG2 ? MEGATAG2_FACTOR : 1;
    return distance * distance / reading.tagCount() * cameraTrust * methodFactor;
  }
}
