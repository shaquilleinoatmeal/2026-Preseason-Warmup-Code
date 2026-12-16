package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Publishes fake Limelight data over NetworkTables and checks what reaches the drivetrain. */
class VisionTest {
  private record Sent(Pose2d pose, double timestamp) {}

  private final NetworkTableInstance nt = NetworkTableInstance.getDefault();
  private final List<Sent> sent = new ArrayList<>();
  private final List<DoubleArrayPublisher> publishers = new ArrayList<>();
  private Vision vision;
  private double yawRate = 0;

  @BeforeEach
  void setup() {
    assertTrue(HAL.initialize(500, 0));
    setEnabled(false);
    vision =
        new Vision(
            time -> Optional.of(new Pose2d(5, 3, Rotation2d.kZero)),
            () -> Rotation2d.fromDegrees(90),
            () -> yawRate,
            (pose, time, stdDevs) -> sent.add(new Sent(pose, time)));
  }

  @AfterEach
  void cleanup() {
    publishers.forEach(DoubleArrayPublisher::close);
    vision.close();
    CommandScheduler.getInstance().unregisterAllSubsystems();
  }

  private void setEnabled(boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  private DoubleArrayPublisher publisher(int camera, String key) {
    var publisher =
        nt.getTable(VisionConstants.CAMERAS.get(camera).name())
            .getDoubleArrayTopic(key)
            .publish(PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));
    publishers.add(publisher);
    return publisher;
  }

  /** Two tags at 3 m, in the layout LimelightHelpers reads. */
  private static double[] frame(double x, double y, double latencyMs) {
    double[] data = new double[11 + 2 * 7];
    data[0] = x;
    data[1] = y;
    data[5] = 45;
    data[6] = latencyMs;
    data[7] = 2;
    data[9] = 3;
    return data;
  }

  @Test
  void sendsBothCamerasOldestFirstAndOnlyOnce() {
    publisher(0, "botpose_wpiblue").set(frame(5.1, 3, 20), 1_000_000);
    publisher(1, "botpose_wpiblue").set(frame(5.2, 3, 60), 1_010_000);
    vision.periodic();

    assertEquals(2, sent.size());
    assertEquals(5.2, sent.get(0).pose().getX(), 1e-9);
    assertEquals(0.95, sent.get(0).timestamp(), 1e-6);
    assertEquals(0.98, sent.get(1).timestamp(), 1e-6);
    assertEquals(45, sent.get(0).pose().getRotation().getDegrees(), 1e-9);

    vision.periodic();
    assertEquals(2, sent.size(), "the same photo must not be used twice");
  }

  @Test
  void aFixNeedsBothHeadingAndPosition() {
    long now = (long) (Timer.getFPGATimestamp() * 1e6);
    publisher(0, "botpose_wpiblue").set(frame(5.1, 3, 0), now);
    vision.periodic();
    assertFalse(vision.hasRecentFix(), "MegaTag1 only gave a heading");
    publisher(0, "botpose_orb_wpiblue").set(frame(5.1, 3, 0), now);
    vision.periodic();
    assertTrue(vision.hasRecentFix());
  }

  @Test
  void enabledUsesOnlyMegaTag2FromAPhoto() {
    setEnabled(true);
    publisher(0, "botpose_wpiblue").set(frame(5.1, 3, 20), 1_000_000);
    publisher(0, "botpose_orb_wpiblue").set(frame(5.3, 3, 20), 1_000_000);
    vision.periodic();
    assertEquals(1, sent.size());
    assertEquals(5.3, sent.get(0).pose().getX(), 1e-9);
  }

  @Test
  void visionCanBeSwitchedOff() {
    vision.setVisionEnabled(false);
    publisher(0, "botpose_wpiblue").set(frame(5.1, 3, 20), 1_000_000);
    vision.periodic();
    assertTrue(sent.isEmpty());
  }

  /** Photos arrive late, so what matters is the turn rate when they were taken. */
  @Test
  void spinCheckUsesTheTurnRateAtThePhoto() {
    SimHooks.pauseTiming();
    try {
      var camera = publisher(0, "botpose_wpiblue");
      double spinning = runFor(0.2, 5);
      double still = runFor(0.2, 0);

      camera.set(frame(5.1, 3, 0), (long) (spinning * 1e6));
      vision.periodic();
      assertTrue(sent.isEmpty(), "taken while spinning, arrived after stopping");

      yawRate = 5;
      camera.set(frame(5.1, 3, 0), (long) (still * 1e6));
      vision.periodic();
      assertEquals(1, sent.size(), "taken while still, arrived after starting to spin");
    } finally {
      SimHooks.resumeTiming();
    }
  }

  /** Returns a time halfway through. */
  private double runFor(double seconds, double newYawRate) {
    yawRate = newYawRate;
    double start = Timer.getFPGATimestamp();
    while (Timer.getFPGATimestamp() < start + seconds) {
      SimHooks.stepTiming(0.02);
      vision.periodic();
    }
    return start + seconds / 2;
  }

  @Test
  void cameraErrorCheckReportsToTheDashboard() {
    vision.startErrorCheck();
    publisher(0, "botpose_wpiblue").set(frame(5.1, 3, 20), 1_000_000);
    vision.periodic();
    vision.finishErrorCheck(Optional.of(new Pose2d(5, 3, Rotation2d.fromDegrees(45))));

    String name = "Tuning/" + VisionConstants.CAMERAS.get(0).name() + "/MEGATAG1/";
    assertEquals(1, SmartDashboard.getNumber(name + "Readings", -1));
    assertEquals(0.1 / Math.sqrt(2) / 2.25, SmartDashboard.getNumber(name + "PositionBaseline", -1), 1e-9);
  }

  @Test
  void givesEachCameraTheRobotHeading() {
    vision.periodic();
    for (var camera : VisionConstants.CAMERAS) {
      double[] heading =
          nt.getTable(camera.name()).getEntry("robot_orientation_set").getDoubleArray(new double[0]);
      assertArrayEquals(new double[] {90, 0, 0, 0, 0, 0}, heading, 1e-9);
    }
  }

  @Test
  void ignoresMalformedData() {
    publisher(0, "botpose_wpiblue").set(new double[] {1, 2, 3}, 1_000_000);
    vision.periodic();
    assertTrue(sent.isEmpty());
  }
}
