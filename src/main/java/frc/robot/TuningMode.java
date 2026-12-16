package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.vision.Vision;
import java.util.Optional;

/**
 * Measurements that only run in TEST mode, WITH THE ROBOT ON THE FLOOR. Results are on the
 * dashboard under "Tuning/".
 *
 * <p>Left bumper (press once): camera error. Park where both cameras see 2+ tags. Measure the
 * robot's center from the blue corner and type it into KnownX, KnownY (meters) and KnownHeadingDeg
 * first. Leaving X and Y at 0 measures only noise, which makes the cameras look too good.
 *
 * <p>Right bumper (hold): wheel size. Needs 4 m of clear floor ahead. Mark the robot's position,
 * hold until it stops, tape the distance it moved, and type it into TapeMeters.
 * NewWheelRadiusInches is then the value for kWheelRadius in TunerConstants.
 */
public final class TuningMode {
  private static final double CAMERA_CHECK_SECONDS = 10;
  private static final double WHEEL_CHECK_SPEED = 0.5; // meters per second
  private static final double WHEEL_CHECK_METERS = 3;
  private static final double SETTLE_SECONDS = 0.75;

  private TuningMode() {}

  public static void configure(
      CommandXboxController controller, CommandSwerveDrivetrain drivetrain, Vision vision) {
    for (String input : new String[] {"KnownX", "KnownY", "KnownHeadingDeg", "TapeMeters"}) {
      SmartDashboard.setDefaultNumber("Tuning/" + input, 0);
    }
    Trigger test = RobotModeTriggers.test();
    test.and(controller.leftBumper()).onTrue(cameraCheck(drivetrain, vision));
    test.and(controller.rightBumper()).onTrue(wheelCheck(drivetrain, controller.rightBumper()));
    test.whileTrue(Commands.run(TuningMode::publishWheelRadius));
  }

  private static Command cameraCheck(CommandSwerveDrivetrain drivetrain, Vision vision) {
    var brake = new SwerveRequest.SwerveDriveBrake();
    return Commands.sequence(
            status("Camera check: let the robot settle"),
            Commands.waitSeconds(SETTLE_SECONDS),
            status("Camera check: measuring, don't touch the robot"),
            Commands.runOnce(vision::startErrorCheck),
            Commands.waitSeconds(CAMERA_CHECK_SECONDS),
            Commands.runOnce(() -> vision.finishErrorCheck(knownSpot())),
            status("Camera check: done"))
        .deadlineFor(drivetrain.applyRequest(() -> brake));
  }

  private static Optional<Pose2d> knownSpot() {
    double x = SmartDashboard.getNumber("Tuning/KnownX", 0);
    double y = SmartDashboard.getNumber("Tuning/KnownY", 0);
    double heading = SmartDashboard.getNumber("Tuning/KnownHeadingDeg", 0);
    return x == 0 && y == 0
        ? Optional.empty()
        : Optional.of(new Pose2d(x, y, Rotation2d.fromDegrees(heading)));
  }

  private static Command wheelCheck(CommandSwerveDrivetrain drivetrain, Trigger held) {
    var straight = new SwerveRequest.PointWheelsAt().withModuleDirection(Rotation2d.kZero);
    var forward =
        new SwerveRequest.RobotCentric()
            .withVelocityX(WHEEL_CHECK_SPEED)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    double[] start = new double[4];
    return Commands.sequence(
        status("Wheel check: driving forward"),
        drivetrain.applyRequest(() -> straight).withTimeout(SETTLE_SECONDS),
        Commands.runOnce(() -> System.arraycopy(wheelMeters(drivetrain), 0, start, 0, 4)),
        drivetrain
            .applyRequest(() -> forward)
            .until(
                () ->
                    !held.getAsBoolean()
                        || distanceSince(start, drivetrain) >= WHEEL_CHECK_METERS),
        // Include the distance it rolls while stopping.
        drivetrain.applyRequest(() -> straight).withTimeout(SETTLE_SECONDS),
        Commands.runOnce(
            () ->
                SmartDashboard.putNumber(
                    "Tuning/WheelMeters", distanceSince(start, drivetrain))),
        status("Wheel check: done. Tape the distance and type it into TapeMeters"));
  }

  /** Uses the wheels alone, because the position estimate includes camera corrections. */
  private static double distanceSince(double[] start, CommandSwerveDrivetrain drivetrain) {
    double[] now = wheelMeters(drivetrain);
    double total = 0;
    for (int i = 0; i < now.length; i++) {
      total += Math.abs(now[i] - start[i]);
    }
    return total / now.length;
  }

  private static double[] wheelMeters(CommandSwerveDrivetrain drivetrain) {
    var positions = drivetrain.getState().ModulePositions;
    double[] meters = new double[positions.length];
    for (int i = 0; i < meters.length; i++) {
      meters[i] = positions[i].distanceMeters;
    }
    return meters;
  }

  private static void publishWheelRadius() {
    double tape = SmartDashboard.getNumber("Tuning/TapeMeters", 0);
    double wheels = SmartDashboard.getNumber("Tuning/WheelMeters", 0);
    if (tape > 0 && wheels > 0) {
      double radius = TunerConstants.FrontLeft.WheelRadius * tape / wheels;
      SmartDashboard.putNumber("Tuning/NewWheelRadiusInches", Units.metersToInches(radius));
    }
  }

  private static Command status(String text) {
    return Commands.runOnce(() -> SmartDashboard.putString("Tuning/Status", text));
  }
}
