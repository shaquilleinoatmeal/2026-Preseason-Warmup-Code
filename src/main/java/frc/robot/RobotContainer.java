// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class RobotContainer {
  private static final int DRIVER_PORT = 0;

  private final double MaxSpeed = 0.85 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  private final double MaxAngularRate = 0.9 * RotationsPerSecond.of(0.75).in(RadiansPerSecond);

  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
      .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // 10% deadband
      .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

  private final Telemetry logger = new Telemetry(MaxSpeed);
  private final CommandXboxController driver = new CommandXboxController(DRIVER_PORT);

  public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    // WPILib convention: X is forward, Y is left, and positive rotation is counterclockwise.
    drivetrain.setDefaultCommand(
        drivetrain.applyRequest(() -> {
          double rotationRate = -driver.getRightX() * MaxAngularRate;
          // Compare with Swerve/MeasuredOmegaDegPerSec (see Telemetry.publishSwerveDebug)
          SmartDashboard.putNumber("Swerve/RightStickX", driver.getRightX());
          SmartDashboard.putNumber("Swerve/CommandedOmegaDegPerSec", Math.toDegrees(rotationRate));
          return drive.withVelocityX(-driver.getLeftY() * MaxSpeed)
              .withVelocityY(-driver.getLeftX() * MaxSpeed)
              .withRotationalRate(rotationRate);
        }));

    // Idle while disabled so the configured neutral mode is applied to the drive motors.
    final var idle = new SwerveRequest.Idle();
    RobotModeTriggers.disabled().whileTrue(
        drivetrain.applyRequest(() -> idle).ignoringDisable(true));

    // A/B mean something else in Test mode (see SwerveTestMode), so only use them outside Test.
    final var notTest = RobotModeTriggers.test().negate();
    driver.a().and(notTest).whileTrue(drivetrain.applyRequest(() -> brake));
    driver.b().and(notTest).whileTrue(drivetrain.applyRequest(() ->
        point.withModuleDirection(new Rotation2d(-driver.getLeftY(), -driver.getLeftX()))));

    // Swerve checks for Test mode (robot on blocks): see SwerveTestMode for the button list.
    SwerveTestMode.configure(driver, drivetrain);

    // Reset field-centric: point the robot away from the driver, then press Start.
    driver.start().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

    drivetrain.registerTelemetry(logger::telemeterize);
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
