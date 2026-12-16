package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.vision.VisionReading.Method;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class CameraErrorCheckTest {
  private static final double TRUST = 0.5;

  private final CameraErrorCheck check = new CameraErrorCheck(TRUST);

  private void add(Method method, double x, double y, double degrees, int tags, double distance) {
    check.add(
        new VisionReading(
            method, new Pose2d(x, y, Rotation2d.fromDegrees(degrees)), 0, 0, tags, distance, 0.1));
  }

  @Test
  void undoesTheStep8Formula() {
    // 2 tags at 3 m: the filter expects baseline * 9 / 2 * 0.5 = baseline * 2.25.
    add(Method.MEGATAG1, 5.09, 3.09, 0, 2, 3);
    add(Method.MEGATAG1, 4.91, 2.91, 0, 2, 3);
    var result = check.result(Optional.empty());
    assertEquals(2, result.readings());
    assertEquals(0.04, result.positionBaseline(), 1e-9);
    assertEquals(5, result.average().getX(), 1e-9);
    assertEquals(3, result.average().getY(), 1e-9);
  }

  @Test
  void megaTag2GivesTheSameBaselineFromHalfTheError() {
    add(Method.MEGATAG2, 5.045, 3.045, 0, 2, 3);
    add(Method.MEGATAG2, 4.955, 2.955, 0, 2, 3);
    var result = check.result(Optional.empty());
    assertEquals(0.04, result.positionBaseline(), 1e-9);
    assertTrue(Double.isNaN(result.headingBaselineRad()), "MegaTag2 has no heading of its own");
  }

  @Test
  void knownSpotCatchesASteadyError() {
    // A crooked mount gives the same wrong answer every time, so there is no noise to see.
    add(Method.MEGATAG1, 5.09, 3.09, 0, 2, 3);
    add(Method.MEGATAG1, 5.09, 3.09, 0, 2, 3);
    assertEquals(0, check.result(Optional.empty()).positionBaseline(), 1e-9);
    var truth = new Pose2d(5, 3, Rotation2d.kZero);
    assertEquals(0.04, check.result(Optional.of(truth)).positionBaseline(), 1e-9);
  }

  @Test
  void headingWrapsAndSkipsSingleTags() {
    add(Method.MEGATAG1, 5, 3, 179, 2, 3);
    add(Method.MEGATAG1, 5, 3, -179, 2, 3);
    add(Method.MEGATAG1, 5, 3, 90, 1, 3);
    var result = check.result(Optional.empty());
    assertEquals(Math.toRadians(1) / 2.25, result.headingBaselineRad(), 1e-6);
    assertEquals(180, Math.abs(result.average().getRotation().getDegrees()), 1e-6);
  }

  @Test
  void noReadings() {
    var result = check.result(Optional.empty());
    assertEquals(0, result.readings());
    assertTrue(Double.isNaN(result.positionBaseline()));
    assertTrue(Double.isNaN(result.headingBaselineRad()));
  }
}
