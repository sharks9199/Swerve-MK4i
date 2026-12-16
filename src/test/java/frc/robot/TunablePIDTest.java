package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.junit.jupiter.api.Test;

class TunablePIDTest {
  @Test
  void keepsDefaultsUntilDashboardChanges() {
    TunablePID pid = new TunablePID("Teste/Padrao", 1.0, 0.1, 0.2);
    TunablePID.Tracker tracker = pid.tracker();
    assertFalse(tracker.changed());
    assertEquals(1.0, pid.kP(), 1e-12);
    assertEquals(0.2, pid.kD(), 1e-12);
  }

  @Test
  void everyTrackerSeesEachChangeOnce() {
    TunablePID pid = new TunablePID("Teste/Mudanca", 1.0, 0.0, 0.0);
    TunablePID.Tracker a = pid.tracker();
    TunablePID.Tracker b = pid.tracker();
    assertFalse(a.changed()); // publica os padroes
    SmartDashboard.putNumber("TunablePID/Teste/Mudanca/kP", 2.5);
    // refresh() e limitado a 200 ms; espera o intervalo passar.
    esperar(250);
    assertTrue(a.changed());
    assertTrue(b.changed());
    assertFalse(a.changed());
    assertEquals(2.5, pid.kP(), 1e-12);

    PIDController controller = pid.novoPIDController();
    assertEquals(2.5, controller.getP(), 1e-12);
  }

  @Test
  void ignoresNonFiniteAndClampsNegativeGains() {
    TunablePID pid = new TunablePID("Teste/Invalido", 1.0, 0.0, 0.0);
    TunablePID.Tracker tracker = pid.tracker();
    tracker.changed();
    SmartDashboard.putNumber("TunablePID/Teste/Invalido/kP", Double.NaN);
    SmartDashboard.putNumber("TunablePID/Teste/Invalido/kD", -3.0);
    esperar(250);
    tracker.changed();
    assertEquals(1.0, pid.kP(), 1e-12);
    assertEquals(0.0, pid.kD(), 1e-12);
  }

  private static void esperar(long ms) {
    try {
      Thread.sleep(ms);
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }
}
