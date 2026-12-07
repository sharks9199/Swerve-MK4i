package frc.robot.sharks.subsystems.swerve.control;

/** Calculates bounded acceleration feedforward voltages for voltage-controlled modules. */
public final class DriveFeedforwardUtil {
  private DriveFeedforwardUtil() {}

  /**
   * Wheel acceleration feedforward: volts = acceleration in m/s^2 times characterized kA.
   * kA must be measured (e.g., SysId); zero selects the separate physical-force model.
   * @return one voltage per swerve module in FL, FR, BL, BR order
   */
  public static double[] calcularVolts(double[] accelerationsMps2, double kAVoltsPerMps2,
      double maxAbsoluteVolts, boolean enabled) {
    double[] output = new double[4];
    if (!enabled || accelerationsMps2 == null || accelerationsMps2.length != 4) return output;
    if (!Double.isFinite(kAVoltsPerMps2) || kAVoltsPerMps2 <= 0
        || !Double.isFinite(maxAbsoluteVolts) || maxAbsoluteVolts <= 0) return output;
    for (int i = 0; i < output.length; i++) {
      double acceleration = accelerationsMps2[i];
      if (Double.isFinite(acceleration)) {
        double volts = acceleration * kAVoltsPerMps2;
        output[i] = Math.max(-maxAbsoluteVolts, Math.min(maxAbsoluteVolts, volts));
      }
    }
    return output;
  }
  /** Ideal motor torque voltage (excludes back EMF already represented by slot kV). */
  public static double voltsPerNewton(double nominalVolts, double stallTorqueNm,
      double wheelRadiusM, double gearRatio) {
    if (!Double.isFinite(nominalVolts) || nominalVolts <= 0
        || !Double.isFinite(stallTorqueNm) || stallTorqueNm <= 0
        || !Double.isFinite(wheelRadiusM) || wheelRadiusM <= 0
        || !Double.isFinite(gearRatio) || gearRatio <= 0) return 0;
    double result = nominalVolts * wheelRadiusM / (stallTorqueNm * gearRatio);
    return Double.isFinite(result) ? result : 0;
  }

  /** Project robot-relative planned wheel forces on the actual requested wheel directions. */
  public static double[] calcularVoltsForca(double[] fx, double[] fy, double[] anglesRad,
      double voltsPerNewton, double maxAbsoluteVolts, boolean enabled) {
    double[] output = new double[4];
    if (!enabled || fx == null || fy == null || anglesRad == null
        || fx.length != 4 || fy.length != 4 || anglesRad.length != 4
        || !Double.isFinite(voltsPerNewton) || voltsPerNewton <= 0
        || !Double.isFinite(maxAbsoluteVolts) || maxAbsoluteVolts <= 0) return output;
    for (int i = 0; i < 4; i++) {
      if (!Double.isFinite(fx[i]) || !Double.isFinite(fy[i]) || !Double.isFinite(anglesRad[i])) continue;
      double volts = voltsPerNewton * (fx[i] * Math.cos(anglesRad[i]) + fy[i] * Math.sin(anglesRad[i]));
      if (Double.isFinite(volts)) output[i] = Math.max(-maxAbsoluteVolts, Math.min(maxAbsoluteVolts, volts));
    }
    return output;
  }

  /** Same wheel reversal and cosine attenuation as the velocity setpoint. */
  public static double alinharVolts(double volts, boolean flipped, double alignmentCosine,
      double optimizedSpeed) {
    if (!Double.isFinite(volts) || !Double.isFinite(alignmentCosine)
        || !Double.isFinite(optimizedSpeed) || Math.abs(optimizedSpeed) < 1e-9) return 0;
    return (flipped ? -volts : volts) * Math.max(0, Math.min(1, alignmentCosine));
  }

  /** Do not use trajectory FF if safety limits invalidate the planned motion. */
  public static boolean allowed(boolean enabled, boolean autonomous, double safetyFactor,
      double linearDifference, double angularDifference, double linearTolerance,
      double angularTolerance, boolean wheelDesaturated) {
    return enabled && autonomous && Double.isFinite(safetyFactor) && safetyFactor >= .99
        && Double.isFinite(linearDifference) && linearDifference >= 0 && linearDifference <= linearTolerance
        && Double.isFinite(angularDifference) && angularDifference >= 0 && angularDifference <= angularTolerance
        && !wheelDesaturated;
  }
}
