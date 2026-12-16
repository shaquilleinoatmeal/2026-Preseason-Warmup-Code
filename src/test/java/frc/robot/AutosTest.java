package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Autos.Start;
import org.junit.jupiter.api.Test;

class AutosTest {
  private static final Pose2d PATH_START = new Pose2d(2, 4, Rotation2d.k180deg);

  private static Pose2d offBy(double meters, double degrees) {
    return new Pose2d(
        PATH_START.getX() + meters,
        PATH_START.getY(),
        PATH_START.getRotation().plus(Rotation2d.fromDegrees(degrees)));
  }

  @Test
  void keepsTheCameraPositionNearTheStart() {
    assertEquals(Start.USE_CAMERAS, Autos.chooseStart(offBy(0.3, 5), true, PATH_START));
    assertEquals(Start.USE_CAMERAS, Autos.chooseStart(offBy(0, -5), true, PATH_START));
  }

  @Test
  void refusesToRunWhenCamerasSayItIsFarAway() {
    assertEquals(Start.WRONG_SPOT, Autos.chooseStart(offBy(0.6, 0), true, PATH_START));
    assertEquals(Start.WRONG_SPOT, Autos.chooseStart(offBy(0, 20), true, PATH_START));
  }

  @Test
  void assumesThePathStartWithoutCameras() {
    assertEquals(Start.ASSUME_PATH_START, Autos.chooseStart(Pose2d.kZero, false, PATH_START));
  }

  @Test
  void correctionSpeedIsLimited() {
    assertEquals(new Translation2d(0.2, 0), Autos.limitCorrection(new Translation2d(0.2, 0)));
    var limited = Autos.limitCorrection(new Translation2d(-6, 8));
    assertEquals(Autos.MAX_CORRECTION_SPEED, limited.getNorm(), 1e-9);
    assertEquals(-0.6, limited.getX() / limited.getNorm(), 1e-9);
    assertEquals(Translation2d.kZero, Autos.limitCorrection(Translation2d.kZero));
  }

  @Test
  void everyAutoPathLoads() {
    for (Autos.Option option : Autos.OPTIONS) {
      assertTrue(Choreo.<SwerveSample>loadTrajectory(option.path()).isPresent(), option.path());
    }
  }
}
