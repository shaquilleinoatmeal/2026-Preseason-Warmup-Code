package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.stream.IntStream;
import org.junit.jupiter.api.Test;

class HubAimTest {
  @Test
  void hubCentersMatchTheOfficialTagMap() {
    var layout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
    assertCenter(HubAim.hub(Alliance.Blue), layout, IntStream.of(18, 20, 21, 26));
    assertCenter(HubAim.hub(Alliance.Red), layout, IntStream.of(2, 4, 5, 10));
  }

  /** The tags are in the middle of, or around, each face, so halfway between the extremes is the center. */
  private static void assertCenter(Translation2d hub, AprilTagFieldLayout layout, IntStream ids) {
    var tags = ids.mapToObj(id -> layout.getTagPose(id).orElseThrow()).toList();
    var x = tags.stream().mapToDouble(t -> t.getX()).summaryStatistics();
    var y = tags.stream().mapToDouble(t -> t.getY()).summaryStatistics();
    assertEquals((x.getMin() + x.getMax()) / 2, hub.getX(), 0.01);
    assertEquals((y.getMin() + y.getMax()) / 2, hub.getY(), 0.01);
  }

  @Test
  void facesTheHubFromEachSide() {
    var hub = new Translation2d(4, 4);
    assertEquals(0, HubAim.heading(new Translation2d(2, 4), hub).getDegrees(), 1e-9);
    assertEquals(90, HubAim.heading(new Translation2d(4, 2), hub).getDegrees(), 1e-9);
    assertEquals(180, Math.abs(HubAim.heading(new Translation2d(6, 4), hub).getDegrees()), 1e-9);
    assertEquals(45, HubAim.heading(new Translation2d(2, 2), hub).getDegrees(), 1e-9);
  }

  @Test
  void turnRateMatchesHowFastTheDirectionReallyChanges() {
    var hub = new Translation2d(4, 4);
    var robot = new Translation2d(1.5, 3);
    var velocity = new Translation2d(0.7, -1.3);
    double dt = 1e-5;
    double measured =
        HubAim.heading(robot.plus(velocity.times(dt)), hub)
                .minus(HubAim.heading(robot, hub))
                .getRadians()
            / dt;
    assertEquals(measured, HubAim.turnRate(robot, velocity, hub), 1e-4);
    assertEquals(0, HubAim.turnRate(hub, velocity, hub), "must not divide by zero on the hub");
  }
}
