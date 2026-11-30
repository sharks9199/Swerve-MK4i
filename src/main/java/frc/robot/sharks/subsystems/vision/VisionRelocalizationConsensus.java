package frc.robot.sharks.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.sharks.Constants;

/** Requires distinct recent MT1 frames near a common pose before an absolute reset. */
final class VisionRelocalizationConsensus {
  private Pose2d reference;
  private double lastTimestamp = -1.0;
  private int count;

  int count() { return count; }

  void reset() {
    reference = null;
    lastTimestamp = -1.0;
    count = 0;
  }

  boolean add(Pose2d pose, double timestamp) {
    if (timestamp <= lastTimestamp) return false;
    if (reference == null || timestamp - lastTimestamp > Constants.Vision.RELOCALIZACAO_IDADE_MAXIMA_S
        || pose.getTranslation().getDistance(reference.getTranslation())
            > Constants.Vision.RELOCALIZACAO_CONSISTENCIA_XY_M
        || Math.abs(pose.getRotation().minus(reference.getRotation()).getRadians())
            > Constants.Vision.RELOCALIZACAO_CONSISTENCIA_HEADING_RAD) {
      reference = pose;
      count = 0;
    }
    lastTimestamp = timestamp;
    return ++count >= Constants.Vision.RELOCALIZACAO_FRAMES;
  }
}
