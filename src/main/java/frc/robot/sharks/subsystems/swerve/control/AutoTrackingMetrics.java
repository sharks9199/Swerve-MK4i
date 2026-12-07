package frc.robot.sharks.subsystems.swerve.control;

/** Sampled estimated pose tracking error for the current autonomous run. */
public final class AutoTrackingMetrics {
  private int samples;
  private double sumPosition, maxPosition, sumHeading, maxHeading;
  public void reset() { samples = 0; sumPosition = maxPosition = sumHeading = maxHeading = 0.0; }
  public void add(double positionM, double headingDeg) {
    if (!Double.isFinite(positionM) || !Double.isFinite(headingDeg) || positionM < 0) return;
    double angle = Math.abs(headingDeg);
    samples++;
    sumPosition += positionM;
    sumHeading += angle;
    maxPosition = Math.max(maxPosition, positionM);
    maxHeading = Math.max(maxHeading, angle);
  }
  public int samples() { return samples; }
  public double meanPositionM() { return samples == 0 ? 0 : sumPosition / samples; }
  public double maxPositionM() { return maxPosition; }
  public double meanHeadingDeg() { return samples == 0 ? 0 : sumHeading / samples; }
  public double maxHeadingDeg() { return maxHeading; }
}
