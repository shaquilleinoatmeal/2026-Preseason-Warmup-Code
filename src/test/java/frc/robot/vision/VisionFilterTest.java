package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.vision.VisionFilter.Outcome;
import frc.robot.vision.VisionFilter.Result;
import frc.robot.vision.VisionFilter.RobotStatus;
import frc.robot.vision.VisionReading.Method;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class VisionFilterTest {
  private static final Pose2d ESTIMATE = pose(5, 3);
  private static final double IGNORED = VisionConstants.IGNORE_STD_DEV;

  private final VisionFilter filter = new VisionFilter(0.5);

  private static Pose2d pose(double x, double y) {
    return new Pose2d(x, y, Rotation2d.kZero);
  }

  private static VisionReading reading(Method method, double x, double y, int tags, double distance) {
    return new VisionReading(method, pose(x, y), 0, 10, tags, distance, 0.1);
  }

  private static RobotStatus enabled(Pose2d estimate) {
    return new RobotStatus(true, true, 0, Optional.of(estimate));
  }

  private static RobotStatus disabled() {
    return new RobotStatus(true, false, 0, Optional.of(ESTIMATE));
  }

  private Outcome outcome(VisionReading reading, RobotStatus status) {
    return filter.process(reading, status).outcome();
  }

  @Test
  void acceptsGoodReading() {
    assertEquals(Outcome.ACCEPTED, outcome(reading(Method.MEGATAG2, 5.2, 3, 2, 3), enabled(ESTIMATE)));
  }

  @Test
  void step1VisionOff() {
    var off = new RobotStatus(false, true, 0, Optional.of(ESTIMATE));
    assertEquals(Outcome.VISION_OFF, outcome(reading(Method.MEGATAG2, 5, 3, 2, 3), off));
  }

  @Test
  void step2InvalidData() {
    assertEquals(Outcome.NO_TAGS, outcome(reading(Method.MEGATAG2, 5, 3, 0, 3), enabled(ESTIMATE)));
    assertEquals(Outcome.BAD_DISTANCE, outcome(reading(Method.MEGATAG2, 5, 3, 2, 0), enabled(ESTIMATE)));
    assertEquals(
        Outcome.BAD_DISTANCE, outcome(reading(Method.MEGATAG2, 5, 3, 2, Double.NaN), enabled(ESTIMATE)));
  }

  @Test
  void step3SpinBothDirections() {
    for (double rate : new double[] {2.1, -2.1}) {
      var spinning = new RobotStatus(true, true, rate, Optional.of(ESTIMATE));
      assertEquals(Outcome.SPINNING, outcome(reading(Method.MEGATAG2, 5, 3, 2, 3), spinning));
    }
  }

  @Test
  void step4DistanceLimitDependsOnTagCount() {
    assertEquals(Outcome.TOO_FAR, outcome(reading(Method.MEGATAG2, 5, 3, 1, 4.1), enabled(ESTIMATE)));
    assertEquals(Outcome.ACCEPTED, outcome(reading(Method.MEGATAG2, 5, 3, 2, 5.9), enabled(ESTIMATE)));
    assertEquals(Outcome.TOO_FAR, outcome(reading(Method.MEGATAG2, 5, 3, 2, 6.1), enabled(ESTIMATE)));
  }

  @Test
  void step5AmbiguityOnlyForSingleTag() {
    for (double ambiguity : new double[] {0.31, Double.NaN}) {
      var one = new VisionReading(Method.MEGATAG2, ESTIMATE, 0, 10, 1, 2, ambiguity);
      assertEquals(Outcome.AMBIGUOUS, outcome(one, enabled(ESTIMATE)));
    }
    var two = new VisionReading(Method.MEGATAG2, ESTIMATE, 0, 10, 2, 2, 0.9);
    assertEquals(Outcome.ACCEPTED, outcome(two, enabled(ESTIMATE)));
  }

  @Test
  void step6ImpossiblePosition() {
    assertEquals(Outcome.OFF_FIELD, outcome(reading(Method.MEGATAG2, -0.1, 3, 2, 3), enabled(ESTIMATE)));
    assertEquals(Outcome.OFF_FIELD, outcome(reading(Method.MEGATAG2, 5, 8.1, 2, 3), enabled(ESTIMATE)));
    assertEquals(Outcome.OFF_FIELD, outcome(reading(Method.MEGATAG2, Double.NaN, 3, 2, 3), enabled(ESTIMATE)));
    for (double height : new double[] {0.9, -0.9}) {
      var high = new VisionReading(Method.MEGATAG2, ESTIMATE, height, 10, 2, 3, 0.1);
      assertEquals(Outcome.OFF_FIELD, outcome(high, enabled(ESTIMATE)));
    }
  }

  @Test
  void step7JumpFromTheWriteUp() {
    assertEquals(Outcome.JUMPED, outcome(reading(Method.MEGATAG2, 6.2, 4.6, 2, 3), enabled(ESTIMATE)));
  }

  @Test
  void step7NeedsAnEstimateWhileEnabled() {
    var none = new RobotStatus(true, true, 0, Optional.empty());
    assertEquals(Outcome.NO_ESTIMATE, outcome(reading(Method.MEGATAG2, 5, 3, 2, 3), none));
  }

  @Test
  void disabledTakesPositionFromMegaTag2AndSkipsJumpCheck() {
    Result result = filter.process(reading(Method.MEGATAG2, 12, 6, 1, 3), disabled());
    assertEquals(Outcome.ACCEPTED, result.outcome());
    assertTrue(result.stdDevs().get(0, 0) < 1);
    assertEquals(IGNORED, result.stdDevs().get(2, 0));
  }

  @Test
  void disabledTakesOnlyHeadingFromMegaTag1() {
    Result result = filter.process(reading(Method.MEGATAG1, 12, 6, 2, 3), disabled());
    assertEquals(Outcome.ACCEPTED, result.outcome());
    assertEquals(IGNORED, result.stdDevs().get(0, 0));
    assertEquals(IGNORED, result.stdDevs().get(1, 0));
    assertEquals(0.06 * 2.25, result.stdDevs().get(2, 0), 1e-9);

    // One tag's heading isn't good enough, so there is nothing to use.
    assertEquals(Outcome.OTHER_METHOD, outcome(reading(Method.MEGATAG1, 12, 6, 1, 3), disabled()));
  }

  @Test
  void enabledUsesMegaTag2Only() {
    assertEquals(Outcome.OTHER_METHOD, outcome(reading(Method.MEGATAG1, 5, 3, 2, 3), enabled(ESTIMATE)));
  }

  @Test
  void recoversWhenSteadyOffsetWhileDriving() {
    // The write-up's table: the estimate moves, the offset stays +1.5 m.
    for (int i = 0; i < 4; i++) {
      double x = 5 + 0.5 * i;
      assertEquals(Outcome.JUMPED, outcome(reading(Method.MEGATAG1, x + 1.5, 3, 2, 3), enabled(pose(x, 3))));
    }
    Result fifth = filter.process(reading(Method.MEGATAG1, 8.5, 3, 2, 3), enabled(pose(7, 3)));
    assertEquals(Outcome.ACCEPTED, fifth.outcome());
    assertTrue(fifth.stdDevs().get(2, 0) < 1, "recovery must also correct the heading");

    // While recovering MegaTag2 waits, because its heading may be wrong.
    assertEquals(Outcome.OTHER_METHOD, outcome(reading(Method.MEGATAG2, 7, 3, 2, 3), enabled(pose(7, 3))));
    assertEquals(Outcome.ACCEPTED, outcome(reading(Method.MEGATAG1, 8.5, 3, 2, 3), enabled(pose(7.2, 3))));

    // A reading that passes normally ends recovery and hands back to MegaTag2.
    assertEquals(Outcome.OTHER_METHOD, outcome(reading(Method.MEGATAG1, 8.5, 3, 2, 3), enabled(pose(8, 3))));
    assertEquals(Outcome.ACCEPTED, outcome(reading(Method.MEGATAG2, 8.5, 3, 2, 3), enabled(pose(8, 3))));
    assertEquals(Outcome.JUMPED, outcome(reading(Method.MEGATAG1, 6.5, 3, 2, 3), enabled(ESTIMATE)));
  }

  @Test
  void recoveryContinuesUntilHeadingAgrees() {
    for (int i = 0; i < 5; i++) {
      filter.process(reading(Method.MEGATAG1, 6.5, 3, 2, 3), enabled(ESTIMATE));
    }
    var turned = new Pose2d(6.4, 3, Rotation2d.fromDegrees(10));
    assertEquals(Outcome.ACCEPTED, outcome(reading(Method.MEGATAG1, 6.5, 3, 2, 3), enabled(turned)));
    // A single tag's heading isn't good enough to end recovery.
    assertEquals(
        Outcome.OTHER_METHOD, outcome(reading(Method.MEGATAG1, 6.5, 3, 1, 3), enabled(pose(6.4, 3))));
    assertEquals(Outcome.OTHER_METHOD, outcome(reading(Method.MEGATAG2, 6.5, 3, 2, 3), enabled(turned)));
    var aligned = new Pose2d(6.4, 3, Rotation2d.fromDegrees(-0.5));
    assertEquals(
        Outcome.OTHER_METHOD, outcome(reading(Method.MEGATAG1, 6.5, 3, 2, 3), enabled(aligned)));
    assertEquals(Outcome.ACCEPTED, outcome(reading(Method.MEGATAG2, 6.5, 3, 2, 3), enabled(aligned)));
  }

  private static VisionReading facing(double degrees, int tags) {
    return new VisionReading(
        Method.MEGATAG1, new Pose2d(5, 3, Rotation2d.fromDegrees(degrees)), 0, 10, tags, 3, 0.1);
  }

  @Test
  void correctsASteadyWrongHeading() {
    // Such as after pressing Start while the robot wasn't facing straight away from the driver.
    for (int i = 0; i < 4; i++) {
      assertEquals(Outcome.HEADING_OFF, outcome(facing(30, 2), enabled(ESTIMATE)));
    }
    Result fifth = filter.process(facing(30, 2), enabled(ESTIMATE));
    assertEquals(Outcome.ACCEPTED, fifth.outcome());
    assertTrue(fifth.stdDevs().get(2, 0) < 1);
    assertEquals(Outcome.OTHER_METHOD, outcome(reading(Method.MEGATAG2, 5, 3, 2, 3), enabled(ESTIMATE)));

    var corrected = new Pose2d(5, 3, Rotation2d.fromDegrees(29.5));
    assertEquals(Outcome.OTHER_METHOD, outcome(facing(30, 2), enabled(corrected)));
    assertEquals(Outcome.ACCEPTED, outcome(reading(Method.MEGATAG2, 5, 3, 2, 3), enabled(corrected)));
  }

  @Test
  void agreesAcrossTheHalfTurnWrap() {
    for (int i = 0; i < 4; i++) {
      outcome(facing(i % 2 == 0 ? 179 : -179, 2), enabled(ESTIMATE));
    }
    assertEquals(Outcome.ACCEPTED, outcome(facing(179, 2), enabled(ESTIMATE)));
  }

  @Test
  void leavesHeadingAloneWithoutGoodEvidence() {
    for (int i = 0; i < 20; i++) {
      // Small differences are normal camera noise.
      assertEquals(Outcome.OTHER_METHOD, outcome(facing(8, 2), enabled(ESTIMATE)));
    }
    for (int i = 0; i < 20; i++) {
      // Readings that flip between two answers disagree with each other.
      assertEquals(Outcome.HEADING_OFF, outcome(facing(i % 2 == 0 ? 30 : -30, 2), enabled(ESTIMATE)));
    }
    for (int i = 0; i < 20; i++) {
      assertEquals(Outcome.OTHER_METHOD, outcome(facing(30, 1), enabled(ESTIMATE)));
    }
  }

  @Test
  void noRecoveryFromScatteredReadings() {
    for (int i = 0; i < 20; i++) {
      double x = i % 2 == 0 ? 7 : 8;
      assertEquals(Outcome.JUMPED, outcome(reading(Method.MEGATAG1, x, 3, 2, 3), enabled(ESTIMATE)));
    }
  }

  @Test
  void noRecoveryFromSingleTagsOrMegaTag2() {
    for (int i = 0; i < 20; i++) {
      assertEquals(Outcome.JUMPED, outcome(reading(Method.MEGATAG1, 6.5, 3, 1, 3), enabled(ESTIMATE)));
      assertEquals(Outcome.JUMPED, outcome(reading(Method.MEGATAG2, 6.5, 3, 2, 3), enabled(ESTIMATE)));
    }
  }

  @Test
  void normalReadingBreaksTheStreak() {
    for (int i = 0; i < 12; i++) {
      boolean normal = i % 4 == 3;
      Outcome expected = normal ? Outcome.OTHER_METHOD : Outcome.JUMPED;
      assertEquals(
          expected, outcome(reading(Method.MEGATAG1, normal ? 5 : 6.5, 3, 2, 3), enabled(ESTIMATE)));
    }
  }

  @Test
  void disablingClearsRecovery() {
    for (int i = 0; i < 5; i++) {
      filter.process(reading(Method.MEGATAG1, 6.5, 3, 2, 3), enabled(ESTIMATE));
    }
    filter.process(reading(Method.MEGATAG1, 6.5, 3, 2, 3), disabled());
    assertEquals(Outcome.JUMPED, outcome(reading(Method.MEGATAG1, 6.5, 3, 2, 3), enabled(ESTIMATE)));
  }

  @Test
  void step8WeightsMatchTheWriteUp() {
    Result mt2 = filter.process(reading(Method.MEGATAG2, 5.2, 3, 2, 3), enabled(ESTIMATE));
    assertEquals(0.045, mt2.stdDevs().get(0, 0), 1e-9);
    assertEquals(IGNORED, mt2.stdDevs().get(2, 0));

    // MegaTag1's position only counts while the robot is lost.
    Result mt1 = null;
    for (int i = 0; i < 5; i++) {
      mt1 = filter.process(reading(Method.MEGATAG1, 6.5, 3, 2, 3), enabled(ESTIMATE));
    }
    assertEquals(0.09, mt1.stdDevs().get(0, 0), 1e-9);
    assertEquals(0.09, mt1.stdDevs().get(1, 0), 1e-9);
    assertTrue(mt1.stdDevs().get(2, 0) < 1);
  }
}
