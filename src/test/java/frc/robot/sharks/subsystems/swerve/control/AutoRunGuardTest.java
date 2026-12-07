package frc.robot.sharks.subsystems.swerve.control;
import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
class AutoRunGuardTest {
  @Test void firstFailureStaysLatchedUntilNextRun() {
    var guard = new AutoRunGuard();
    assertFalse(guard.failed());
    guard.fail("Path 1: TIMEOUT");
    guard.fail("Interrupted");
    assertTrue(guard.failed());
    assertEquals("Path 1: TIMEOUT", guard.reason());
    guard.reset();
    assertFalse(guard.failed());
  }
}
