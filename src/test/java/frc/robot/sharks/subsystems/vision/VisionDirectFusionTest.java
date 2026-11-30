package frc.robot.sharks.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import frc.robot.LimelightHelpers;

class VisionDirectFusionTest {
  @Test void directFusionDistanceIsBounded() {
    assertTrue(Vision.isDirectDistance(3.0));
    assertFalse(Vision.isDirectDistance(3.01));
    assertFalse(Vision.isDirectDistance(0.0));
    assertFalse(Vision.isDirectDistance(Double.NaN));
  }

  @Test void unknownAmbiguityCanAidTranslationButNotHeading() {
    assertTrue(Vision.translationAmbiguityAllowed(-1.0));
    assertTrue(Vision.translationAmbiguityAllowed(0.5));
    assertFalse(Vision.translationAmbiguityAllowed(0.71));
    assertFalse(Vision.translationAmbiguityAllowed(Double.NaN));
    assertFalse(Vision.knownGoodAmbiguity(-1.0, 0.15));
    assertFalse(Vision.knownGoodAmbiguity(0.5, 0.15));
    assertTrue(Vision.knownGoodAmbiguity(0.1, 0.15));
  }

  @Test void helperPreservesPoseWhenFiducialMetadataIsMissing() {
    double[] frame = {5, 3, 0, 0, 0, 45, 30, 1, 0, 2, 0.5};
    var estimate = LimelightHelpers.parseBotPoseEstimate(
        new TimestampedDoubleArray(2_000_000L, 2_000_000L, frame), false);
    assertNotNull(estimate);
    assertEquals(5.0, estimate.pose.getX(), 1e-9);
    assertEquals(3.0, estimate.pose.getY(), 1e-9);
    assertEquals(1.97, estimate.timestampSeconds, 1e-9);
    assertEquals(1, estimate.tagCount);
    assertEquals(0, estimate.rawFiducials.length);
  }

  @Test void helperRejectsMalformedPose() {
    assertNull(LimelightHelpers.parseBotPoseEstimate(
        new TimestampedDoubleArray(2_000_000L, 2_000_000L, new double[] {5, 3}), false));
    double[] invalid = {5, 3, 0, 0, 0, 45, 30, -1, 0, 2, 0.5};
    assertNull(LimelightHelpers.parseBotPoseEstimate(
        new TimestampedDoubleArray(2_000_000L, 2_000_000L, invalid), false));
  }
}
