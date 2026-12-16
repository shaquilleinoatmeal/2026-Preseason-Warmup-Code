package frc.robot.vision;

import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.vision.VisionFilter.Outcome;
import frc.robot.vision.VisionFilter.Result;
import frc.robot.vision.VisionFilter.RobotStatus;
import frc.robot.vision.VisionReading.Method;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.EnumMap;
import java.util.EnumSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Runs both Limelights and sends their good readings to the drivetrain's pose estimator. */
public class Vision extends SubsystemBase implements AutoCloseable {
  @FunctionalInterface
  public interface MeasurementConsumer {
    /** Timestamp is in FPGA time. */
    void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
  }

  private static final double YAW_RATE_HISTORY_SECONDS = 1.0;
  private static final double RECENT_FIX_SECONDS = 1.0;

  /** Readings worth measuring: they passed steps 1-6, whatever happened after that. */
  private static final Set<Outcome> MEASURABLE =
      EnumSet.of(Outcome.ACCEPTED, Outcome.JUMPED, Outcome.HEADING_OFF, Outcome.OTHER_METHOD);

  private record Accepted(VisionReading reading, Matrix<N3, N1> stdDevs) {}

  private static class Camera {
    final String name;
    final String logName;
    final double trust;
    final LimelightCamera limelight;
    final VisionFilter filter;
    final Map<Outcome, Integer> counts = new EnumMap<>(Outcome.class);
    final Map<Method, CameraErrorCheck> errorChecks = new EnumMap<>(Method.class);

    Camera(VisionConstants.CameraConfig config) {
      name = config.name();
      trust = config.trust();
      logName = "Vision/" + config.name() + "/";
      limelight = new LimelightCamera(config.name());
      filter = new VisionFilter(config.trust());
    }
  }

  private final DoubleFunction<Optional<Pose2d>> poseAtTime;
  private final Supplier<Rotation2d> heading;
  private final DoubleSupplier yawRateRadPerSec;
  private final MeasurementConsumer addMeasurement;
  private final List<Camera> cameras = VisionConstants.CAMERAS.stream().map(Camera::new).toList();

  private final TimeInterpolatableBuffer<Double> yawRates =
      TimeInterpolatableBuffer.createDoubleBuffer(YAW_RATE_HISTORY_SECONDS);

  private boolean visionEnabled = true;
  private boolean headingSet = false;
  private double lastHeadingFixSeconds = Double.NEGATIVE_INFINITY;
  private double lastPositionFixSeconds = Double.NEGATIVE_INFINITY;

  /**
   * @param poseAtTime the estimated position at an FPGA time
   * @param heading the estimated heading, where 0 faces the red alliance wall
   */
  public Vision(
      DoubleFunction<Optional<Pose2d>> poseAtTime,
      Supplier<Rotation2d> heading,
      DoubleSupplier yawRateRadPerSec,
      MeasurementConsumer addMeasurement) {
    this.poseAtTime = poseAtTime;
    this.heading = heading;
    this.yawRateRadPerSec = yawRateRadPerSec;
    this.addMeasurement = addMeasurement;
  }

  /** Step 1: turn vision off for autos that are more reliable on odometry alone. */
  public void setVisionEnabled(boolean enabled) {
    visionEnabled = enabled;
  }

  /** True if the cameras just set both position and heading, which they only do while disabled. */
  public boolean hasRecentFix() {
    double olderFix = Math.min(lastHeadingFixSeconds, lastPositionFixSeconds);
    return Timer.getFPGATimestamp() - olderFix < RECENT_FIX_SECONDS;
  }

  /** Starts collecting readings from every camera. Keep the robot parked. */
  public void startErrorCheck() {
    for (Camera camera : cameras) {
      for (Method method : Method.values()) {
        camera.errorChecks.put(method, new CameraErrorCheck(camera.trust));
      }
    }
  }

  /**
   * Stops collecting and puts the results on the dashboard under "Tuning/".
   *
   * @param knownSpot where the robot really is, or empty to measure only noise
   */
  public void finishErrorCheck(Optional<Pose2d> knownSpot) {
    for (Camera camera : cameras) {
      camera.errorChecks.forEach(
          (method, check) -> {
            String name = "Tuning/" + camera.name + "/" + method + "/";
            var result = check.result(knownSpot);
            SmartDashboard.putNumber(name + "Readings", result.readings());
            SmartDashboard.putNumber(name + "AverageX", result.average().getX());
            SmartDashboard.putNumber(name + "AverageY", result.average().getY());
            SmartDashboard.putNumber(name + "PositionBaseline", result.positionBaseline());
            if (method == Method.MEGATAG1) {
              SmartDashboard.putNumber(
                  name + "AverageHeadingDeg", result.average().getRotation().getDegrees());
              SmartDashboard.putNumber(name + "HeadingBaseline", result.headingBaselineRad());
            }
          });
      camera.errorChecks.clear();
    }
  }

  @Override
  public void periodic() {
    Rotation2d currentHeading = heading.get();
    cameras.forEach(camera -> camera.limelight.setRobotHeading(currentHeading));
    NetworkTableInstance.getDefault().flush(); // send the heading now, not at the next update

    boolean robotEnabled = DriverStation.isEnabled();
    yawRates.addSample(Timer.getFPGATimestamp(), yawRateRadPerSec.getAsDouble());
    List<Accepted> accepted = new ArrayList<>();

    for (Camera camera : cameras) {
      for (VisionReading reading : camera.limelight.getNewReadings()) {
        var status =
            new RobotStatus(
                visionEnabled,
                robotEnabled,
                yawRates.getSample(reading.timestampSeconds()).orElseThrow(), // never empty
                poseAtTime.apply(reading.timestampSeconds()));
        Result result = camera.filter.process(reading, status);
        log(camera, reading, result.outcome());
        CameraErrorCheck errorCheck = camera.errorChecks.get(reading.method());
        if (errorCheck != null && MEASURABLE.contains(result.outcome())) {
          errorCheck.add(reading);
        }
        if (result.outcome() == Outcome.ACCEPTED) {
          accepted.add(new Accepted(reading, result.stdDevs()));
        }
      }
      SmartDashboard.putBoolean(camera.logName + "Connected", camera.limelight.isConnected());
    }

    // Step 9: oldest first, because adding an older photo deletes corrections from newer ones.
    accepted.sort(Comparator.comparingDouble(a -> a.reading().timestampSeconds()));
    for (Accepted a : accepted) {
      addMeasurement.accept(a.reading().pose(), a.reading().timestampSeconds(), a.stdDevs());
      if (a.reading().method() == Method.MEGATAG1) { // only accepted when it can set heading
        headingSet = true;
        lastHeadingFixSeconds = a.reading().timestampSeconds();
      } else {
        lastPositionFixSeconds = a.reading().timestampSeconds();
      }
    }
    SmartDashboard.putBoolean("Vision/HeadingSet", headingSet);
  }

  /** Step 10: live counts on the dashboard, and every reading in the CTRE log next to DriveState. */
  private static void log(Camera camera, VisionReading reading, Outcome outcome) {
    if (outcome == Outcome.NO_TAGS || outcome == Outcome.OTHER_METHOD) {
      return; // normal, and would bury the useful results
    }
    int count = camera.counts.merge(outcome, 1, Integer::sum);
    SmartDashboard.putNumber(camera.logName + outcome, count);

    String name = camera.logName + reading.method() + "/";
    SignalLogger.writeString(name + "Outcome", outcome.name());
    SignalLogger.writeStruct(name + "Pose", Pose2d.struct, reading.pose());
  }

  @Override
  public void close() {
    cameras.forEach(camera -> camera.limelight.close());
  }
}
