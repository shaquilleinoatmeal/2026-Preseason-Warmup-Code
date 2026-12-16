package frc.robot;

import choreo.Choreo;
import choreo.auto.AutoFactory;
import choreo.trajectory.SwerveSample;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.vision.Vision;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

/**
 * Follows Choreo paths from src/main/deploy/choreo. Paths are drawn for blue and flipped for red.
 *
 * <p>To add an auto, put its .traj file in that folder and add a line to OPTIONS.
 */
public class Autos {
  /**
   * @param path the .traj file name, without the extension
   * @param useVision false to run on odometry alone (step 1 of the vision filter)
   */
  record Option(String name, String path, boolean useVision) {}

  static final List<Option> OPTIONS =
      List.of(
          new Option("Drive Forward", "DriveForward", true),
          new Option("Drive Forward (no vision)", "DriveForward", false));

  enum Start {
    /** The cameras agree the robot is near the start, so keep their more exact position. */
    USE_CAMERAS,
    /** No tags in view, so trust that the robot was placed exactly on the start. */
    ASSUME_PATH_START,
    /** The cameras say the robot is somewhere else. Following the path would make it lunge. */
    WRONG_SPOT
  }

  private static final double MAX_START_METERS = 0.5;
  private static final double MAX_START_DEGREES = 15;

  // Starting points to tune on the robot: speed to add per meter, or radian, of error.
  private static final double POSITION_KP = 2.0;
  private static final double HEADING_KP = 3.0;

  /** Meters per second. Keeps a sudden camera correction from making the robot lunge. */
  static final double MAX_CORRECTION_SPEED = 1.0;

  private final CommandSwerveDrivetrain drivetrain;
  private final Vision vision;
  private final AutoFactory factory;
  private final SendableChooser<Option> chooser = new SendableChooser<>();
  private final Map<String, Pose2d> blueStarts = new HashMap<>();
  private final Map<String, Pose2d> redStarts = new HashMap<>();

  private final SwerveRequest.ApplyFieldSpeeds followRequest = new SwerveRequest.ApplyFieldSpeeds();
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();
  private final PIDController headingController = new PIDController(HEADING_KP, 0, 0);

  public Autos(CommandSwerveDrivetrain drivetrain, Vision vision) {
    this.drivetrain = drivetrain;
    this.vision = vision;
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    factory = new AutoFactory(this::pose, drivetrain::resetPose, this::follow, true, drivetrain);

    chooser.setDefaultOption("Nothing", null);
    for (Option option : OPTIONS) {
      chooser.addOption(option.name(), option);
      Choreo.<SwerveSample>loadTrajectory(option.path())
          .ifPresent(
              path -> {
                path.getInitialPose(false).ifPresent(p -> blueStarts.put(option.path(), p));
                path.getInitialPose(true).ifPresent(p -> redStarts.put(option.path(), p));
              });
    }
    SmartDashboard.putData("Auto/Choice", chooser);
    // The first path otherwise starts late while Java loads its code.
    CommandScheduler.getInstance().schedule(factory.warmupCmd().ignoringDisable(true));
  }

  private Pose2d pose() {
    return drivetrain.getState().Pose;
  }

  /** Call when auto starts: it decides the starting position right away. */
  public Command getSelected() {
    Option option = chooser.getSelected();
    if (option == null) {
      return stayStill();
    }
    Optional<Pose2d> pathStart = pathStart(option);
    if (pathStart.isEmpty()) {
      DriverStation.reportError("Auto skipped: no alliance or no path file", false);
      return stayStill();
    }

    Start start = chooseStart(pose(), vision.hasRecentFix(), pathStart.get());
    if (start == Start.WRONG_SPOT) {
      DriverStation.reportError("Auto skipped: robot is not at the start of the path", false);
      return stayStill();
    }
    Command setStart =
        start == Start.USE_CAMERAS
            ? Commands.none()
            : drivetrain
                .runOnce(() -> drivetrain.resetPose(pathStart.get()))
                // Don't follow the path until the new position is in use.
                .andThen(
                    Commands.waitUntil(
                            () -> chooseStart(pose(), true, pathStart.get()) == Start.USE_CAMERAS)
                        .withTimeout(0.2));

    return Commands.sequence(
            Commands.runOnce(() -> vision.setVisionEnabled(option.useVision())),
            setStart,
            factory.trajectoryCmd(option.path()),
            stayStill())
        .finallyDo(() -> vision.setVisionEnabled(true));
  }

  private Command stayStill() {
    return drivetrain.applyRequest(() -> idle);
  }

  /** Empty until the Driver Station knows the alliance, or if the path file is missing. */
  private Optional<Pose2d> pathStart(Option option) {
    return DriverStation.getAlliance()
        .map(alliance -> (alliance == Alliance.Red ? redStarts : blueStarts).get(option.path()));
  }

  static Start chooseStart(Pose2d estimate, boolean camerasSeeTags, Pose2d pathStart) {
    if (!camerasSeeTags) {
      return Start.ASSUME_PATH_START;
    }
    double meters = estimate.getTranslation().getDistance(pathStart.getTranslation());
    double degrees =
        Math.abs(estimate.getRotation().minus(pathStart.getRotation()).getDegrees());
    return meters <= MAX_START_METERS && degrees <= MAX_START_DEGREES
        ? Start.USE_CAMERAS
        : Start.WRONG_SPOT;
  }

  /** Drives at the path's speed, plus a correction toward where the path says to be. */
  private void follow(SwerveSample sample) {
    Pose2d pose = pose();
    Translation2d correction =
        limitCorrection(
            new Translation2d(sample.x - pose.getX(), sample.y - pose.getY()).times(POSITION_KP));
    double turnCorrection =
        headingController.calculate(pose.getRotation().getRadians(), sample.heading);
    drivetrain.setControl(
        followRequest.withSpeeds(
            new ChassisSpeeds(
                sample.vx + correction.getX(),
                sample.vy + correction.getY(),
                sample.omega + turnCorrection)));
  }

  static Translation2d limitCorrection(Translation2d correction) {
    double speed = correction.getNorm();
    return speed > MAX_CORRECTION_SPEED
        ? correction.times(MAX_CORRECTION_SPEED / speed)
        : correction;
  }

  /** Call while disabled: shows the drive team, before the match, what auto will do. */
  public void showStatus() {
    Option option = chooser.getSelected();
    String status;
    if (option == null) {
      status = "Nothing selected";
    } else if (pathStart(option).isEmpty()) {
      status = "NOT READY: no alliance from the Driver Station, or no path file";
    } else {
      Pose2d start = pathStart(option).get();
      String spot =
          String.format(
              "(%.2f, %.2f) facing %.0f deg",
              start.getX(), start.getY(), start.getRotation().getDegrees());
      status =
          switch (chooseStart(pose(), vision.hasRecentFix(), start)) {
            case USE_CAMERAS -> "READY: cameras confirm the start";
            case ASSUME_PATH_START -> "NO TAGS SEEN: place the robot exactly at " + spot;
            case WRONG_SPOT -> "WILL NOT RUN: move the robot to " + spot;
          };
    }
    SmartDashboard.putString("Auto/Status", status);
  }
}
