package frc.robot.sharks.subsystems.swerve.control;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

import frc.robot.sharks.subsystems.swerve.control.DriveFeedforwardUtil;

@SuppressWarnings("unused")
class DriveFeedforwardUtilTest {
  @Test void disabledByDefault() {
    assertArrayEquals(new double[4], DriveFeedforwardUtil.calcularVolts(
        new double[]{20, -20, 30, 40}, 0.1, 2, false));
  }

  @Test void clampsAndRejectsNonFinite() {
    assertArrayEquals(new double[]{2, -2, 0, 0.5}, DriveFeedforwardUtil.calcularVolts(
        new double[]{50, -50, Double.NaN, 5}, 0.1, 2, true), 1e-8);
  }

  @Test void refusesUncalibratedGain() {
    assertArrayEquals(new double[4], DriveFeedforwardUtil.calcularVolts(
        new double[]{1, 2, 3, 4}, 0.0, 2, true));
  }

  @Test void rejectsWrongModuleCount() {
    assertArrayEquals(new double[4], DriveFeedforwardUtil.calcularVolts(
        new double[]{1, 2}, 0.1, 2, true));
  }
  @Test void projectedForcesAndReverse() {
    double[] v = DriveFeedforwardUtil.calcularVoltsForca(new double[]{100,0,-100,Double.NaN},
        new double[]{0,100,0,0},new double[]{0,Math.PI/2,0,0},.01,2,true);
    assertArrayEquals(new double[]{1,1,-1,0},v,1e-9);
    assertEquals(-.5,DriveFeedforwardUtil.alinharVolts(v[0],true,.5,-1),1e-9);
    assertEquals(0,DriveFeedforwardUtil.alinharVolts(v[0],false,1,0),1e-9);
  }
  @Test void refusesFeedforwardWhenSafetyChangesMotion() {
    assertTrue(DriveFeedforwardUtil.allowed(true,true,1,0,0,.05,.1,false));
    assertFalse(DriveFeedforwardUtil.allowed(true,true,.8,0,0,.05,.1,false));
    assertFalse(DriveFeedforwardUtil.allowed(true,true,1,.1,0,.05,.1,false));
    assertFalse(DriveFeedforwardUtil.allowed(true,true,1,0,0,.05,.1,true));
  }
}
