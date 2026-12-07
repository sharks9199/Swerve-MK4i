package frc.robot.sharks.subsystems.swerve.control;
import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
class AutoTrackingMetricsTest {
  @Test void meanMaxAndReset() {
    var metrics = new AutoTrackingMetrics();
    metrics.add(0.10, -4); metrics.add(0.30, 8); metrics.add(Double.NaN, 2);
    assertEquals(2, metrics.samples());
    assertEquals(0.20, metrics.meanPositionM(), 1e-9);
    assertEquals(0.30, metrics.maxPositionM(), 1e-9);
    assertEquals(6, metrics.meanHeadingDeg(), 1e-9);
    assertEquals(8, metrics.maxHeadingDeg(), 1e-9);
    metrics.reset(); assertEquals(0, metrics.samples());
  }
}
