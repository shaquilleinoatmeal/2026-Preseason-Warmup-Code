package frc.robot.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.vision.VisionReading.Method;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/**
 * Reads one Limelight over NetworkTables.
 *
 * <p>Reads the raw data instead of using LimelightHelpers, whose pose estimate leaves out height and
 * only gives the latest photo.
 */
public class LimelightCamera implements AutoCloseable {
  // Layout: x, y, z, roll, pitch, yaw, latency (ms), tag count, tag span, average distance, average
  // area, then 7 values per tag, the last of which is ambiguity.
  private static final int HEADER_LENGTH = 11;
  private static final int VALUES_PER_TAG = 7;
  private static final double CONNECTION_TIMEOUT_SECONDS = 0.5;

  private final DoubleArraySubscriber megaTag1;
  private final DoubleArraySubscriber megaTag2;
  private final DoubleSubscriber heartbeat;
  private final DoubleArrayPublisher robotOrientation;

  public LimelightCamera(String name) {
    NetworkTable table = NetworkTableInstance.getDefault().getTable(name);
    megaTag1 = subscribe(table, "botpose_wpiblue");
    megaTag2 = subscribe(table, "botpose_orb_wpiblue");
    heartbeat = table.getDoubleTopic("hb").subscribe(0);
    robotOrientation = table.getDoubleArrayTopic("robot_orientation_set").publish();
  }

  private static DoubleArraySubscriber subscribe(NetworkTable table, String key) {
    return table
        .getDoubleArrayTopic(key)
        .subscribe(
            new double[0],
            PubSubOption.sendAll(true),
            PubSubOption.keepDuplicates(true),
            PubSubOption.pollStorage(20));
  }

  /** MegaTag2 needs this every loop. The 2+ has no gyro of its own. */
  public void setRobotHeading(Rotation2d heading) {
    robotOrientation.set(new double[] {heading.getDegrees(), 0, 0, 0, 0, 0});
  }

  /** Returns every reading since the last call, oldest first. */
  public List<VisionReading> getNewReadings() {
    List<VisionReading> readings = new ArrayList<>();
    addReadings(readings, Method.MEGATAG1, megaTag1);
    addReadings(readings, Method.MEGATAG2, megaTag2);
    readings.sort(Comparator.comparingDouble(VisionReading::timestampSeconds));
    return readings;
  }

  private static void addReadings(
      List<VisionReading> readings, Method method, DoubleArraySubscriber subscriber) {
    for (var update : subscriber.readQueue()) {
      double[] data = update.value;
      if (data.length < HEADER_LENGTH) {
        continue;
      }
      int tagCount = (int) data[7];
      boolean hasTagData = tagCount > 0 && data.length == HEADER_LENGTH + VALUES_PER_TAG * tagCount;
      readings.add(
          new VisionReading(
              method,
              new Pose2d(data[0], data[1], Rotation2d.fromDegrees(data[5])),
              data[2],
              update.timestamp / 1e6 - data[6] / 1e3,
              tagCount,
              data[9],
              hasTagData ? data[HEADER_LENGTH + VALUES_PER_TAG - 1] : Double.NaN));
    }
  }

  /** The heartbeat changes with every photo, even when no tags are in view. */
  public boolean isConnected() {
    long lastChange = heartbeat.getLastChange();
    return lastChange > 0
        && Timer.getFPGATimestamp() - lastChange / 1e6 < CONNECTION_TIMEOUT_SECONDS;
  }

  @Override
  public void close() {
    megaTag1.close();
    megaTag2.close();
    heartbeat.close();
    robotOrientation.close();
  }
}
