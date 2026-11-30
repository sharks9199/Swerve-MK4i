package frc.robot.sharks.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class VisionRelocalizationConsensusTest {
  private Pose2d pose(double x, double y, double degrees) {
    return new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
  }

  @Test void threeDistinctConsistentFramesAreRequired() {
    var consensus = new VisionRelocalizationConsensus();
    assertFalse(consensus.add(pose(5, 3, 179), 1.00));
    assertFalse(consensus.add(pose(5, 3, 179), 1.00));
    assertEquals(1, consensus.count());
    assertFalse(consensus.add(pose(5.05, 3, -179), 1.04));
    assertTrue(consensus.add(pose(5.08, 3, 180), 1.08));
  }

  @Test void outlierRestartsConfirmation() {
    var consensus = new VisionRelocalizationConsensus();
    assertFalse(consensus.add(pose(5, 3, 0), 1.00));
    assertFalse(consensus.add(pose(5, 3, 0), 1.04));
    assertFalse(consensus.add(pose(7, 3, 0), 1.08));
    assertEquals(1, consensus.count());
    assertFalse(consensus.add(pose(7, 3, 30), 1.12));
    assertEquals(1, consensus.count());
  }

  @Test void staleGapAndResetRestartConfirmation() {
    var consensus = new VisionRelocalizationConsensus();
    assertFalse(consensus.add(pose(5, 3, 0), 1.00));
    assertFalse(consensus.add(pose(5, 3, 0), 1.04));
    assertFalse(consensus.add(pose(5, 3, 0), 1.50));
    assertEquals(1, consensus.count());
    consensus.reset();
    assertEquals(0, consensus.count());
  }
}
