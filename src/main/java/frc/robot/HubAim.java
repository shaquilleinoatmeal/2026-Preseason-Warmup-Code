package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import java.util.function.DoubleSupplier;

/**
 * Keeps the robot facing our alliance's hub while the driver moves it.
 *
 * <p>Uses the position estimate, so it works without a tag in view, but it is only as accurate as
 * that estimate. It points at the hub's center and does not lead a shot taken while moving.
 */
public class HubAim {
  // Center of the four tag faces in WPILib's 2026-rebuilt-welded map.
  private static final Translation2d BLUE_HUB = new Translation2d(4.626, 4.035);
  private static final Translation2d RED_HUB = new Translation2d(11.915, 4.035);

  /** Which side of the robot points at the hub. Use Rotation2d.k180deg if it shoots backward. */
  private static final Rotation2d SHOOTER_SIDE = Rotation2d.kZero;

  // Starting point to tune on the robot: turn speed to add per radian of error.
  private static final double HEADING_KP = 7.0;
  private static final double ON_TARGET_DEGREES = 2.0;

  /** Closer than this, the direction to the center is meaningless. The hub itself is wider. */
  private static final double MIN_DISTANCE_METERS = 0.3;

  private final CommandSwerveDrivetrain drivetrain;
  private final SwerveRequest.FieldCentricFacingAngle request;

  public HubAim(CommandSwerveDrivetrain drivetrain, double maxSpeed, double maxAngularRate) {
    this.drivetrain = drivetrain;
    request =
        new SwerveRequest.FieldCentricFacingAngle()
            .withDeadband(maxSpeed * 0.1) // same as normal driving
            .withMaxAbsRotationalRate(maxAngularRate)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
            .withHeadingPID(HEADING_KP, 0, 0);
  }

  /** Takes the same stick speeds as normal driving; only the turning is automatic. */
  public Command drive(DoubleSupplier velocityX, DoubleSupplier velocityY) {
    return drivetrain
        .applyRequest(
            () -> {
              aim();
              return request
                  .withVelocityX(velocityX.getAsDouble())
                  .withVelocityY(velocityY.getAsDouble());
            })
        .finallyDo(() -> SmartDashboard.putBoolean("Aim/OnTarget", false));
  }

  private void aim() {
    var state = drivetrain.getState();
    Translation2d robot = state.Pose.getTranslation();
    Translation2d hub = hub(DriverStation.getAlliance().orElse(Alliance.Blue));
    ChassisSpeeds speeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(state.Speeds, state.Pose.getRotation());
    var velocity = new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);

    Rotation2d target = heading(robot, hub).minus(SHOOTER_SIDE);
    // The request measures this from the driver's point of view, which is turned around on red.
    request
        .withTargetDirection(target.minus(drivetrain.getOperatorForwardDirection()))
        .withTargetRateFeedforward(turnRate(robot, velocity, hub));

    double error = target.minus(state.Pose.getRotation()).getDegrees();
    SmartDashboard.putNumber("Aim/ErrorDeg", error);
    SmartDashboard.putNumber("Aim/HubDistanceMeters", robot.getDistance(hub));
    SmartDashboard.putBoolean("Aim/OnTarget", Math.abs(error) <= ON_TARGET_DEGREES);
  }

  static Translation2d hub(Alliance alliance) {
    return alliance == Alliance.Red ? RED_HUB : BLUE_HUB;
  }

  static Rotation2d heading(Translation2d robot, Translation2d hub) {
    return hub.minus(robot).getAngle();
  }

  /** How fast the direction to the hub changes as the robot drives past it, in radians/second. */
  static double turnRate(Translation2d robot, Translation2d velocity, Translation2d hub) {
    Translation2d toHub = hub.minus(robot);
    double distance = toHub.getNorm();
    if (distance < MIN_DISTANCE_METERS) {
      return 0;
    }
    return (toHub.getY() * velocity.getX() - toHub.getX() * velocity.getY())
        / (distance * distance);
  }
}
