package frc.robot.sharks.subsystems.swerve.control;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.sharks.Constants.Autonomo;
import org.junit.jupiter.api.Test;

class PoseCorrectionControllerTest {
  @Test
  void transformsFieldCorrectionToRobotFrameAndCapsVector() {
    var current = new Pose2d(0, 0, Rotation2d.fromDegrees(90));
    var target = new Pose2d(2, 0, Rotation2d.fromDegrees(90));
    var result = PoseCorrectionController.calculate(current, target, new ChassisSpeeds());
    assertEquals(0, result.speeds().vxMetersPerSecond, 1e-9);
    assertEquals(-Autonomo.CORRECAO_MAX_MPS, result.speeds().vyMetersPerSecond, 1e-9);
    assertFalse(result.settled());
  }

  @Test
  void usesShortestAngleAcross180Degrees() {
    var current = new Pose2d(0, 0, Rotation2d.fromDegrees(170));
    var target = new Pose2d(0, 0, Rotation2d.fromDegrees(-170));
    var result = PoseCorrectionController.calculate(current, target, new ChassisSpeeds());
    assertEquals(Math.toRadians(20), result.headingErrorRad(), 1e-9);
    assertTrue(result.speeds().omegaRadiansPerSecond > 0);
    assertTrue(result.speeds().omegaRadiansPerSecond <= Autonomo.CORRECAO_MAX_OMEGA_RAD_S);
  }

  @Test
  void requiresRobotToBeNearlyStoppedBeforeSettling() {
    var pose = new Pose2d();
    assertFalse(PoseCorrectionController.calculate(pose, pose, new ChassisSpeeds(1, 0, 0)).settled());
    assertFalse(PoseCorrectionController.calculate(pose, pose, new ChassisSpeeds(0, 0, 1)).settled());
    var result = PoseCorrectionController.calculate(pose, pose, new ChassisSpeeds());
    assertTrue(result.settled());
    assertEquals(0, result.speeds().vxMetersPerSecond, 1e-9);
    assertEquals(0, result.speeds().omegaRadiansPerSecond, 1e-9);
  }

  @Test
  void invalidMeasurementsDoNotGenerateMotion() {
    var result = PoseCorrectionController.calculate(new Pose2d(), new Pose2d(),
        new ChassisSpeeds(Double.NaN, 0, 0));
    assertFalse(result.settled());
    assertEquals(0, result.speeds().vxMetersPerSecond, 1e-9);
    assertEquals(0, result.speeds().omegaRadiansPerSecond, 1e-9);
  }
}
