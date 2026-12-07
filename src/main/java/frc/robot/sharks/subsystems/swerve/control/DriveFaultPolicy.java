package frc.robot.sharks.subsystems.swerve.control;

/** Separates diagnostic warnings (gyro/short odometry loss) from genuine interlocks. */
public final class DriveFaultPolicy {
  private DriveFaultPolicy() {}
  public static boolean modulesHealthy(boolean[] connected) {
    if (connected == null || connected.length != 4) return false;
    for (boolean value : connected) if (!value) return false;
    return true;
  }
  /** Only transient communication errors with finite feedback may receive a brief grace period. */
  public static final class ModuleWatchdog {
    private double lastHealthy = Double.NaN;
    public boolean update(boolean connected, boolean finiteFeedback, double now, double grace) {
      if (!Double.isFinite(now) || !Double.isFinite(grace) || grace < 0 || !finiteFeedback) return true;
      if (connected) { lastHealthy = now; return false; }
      return !Double.isFinite(lastHealthy) || now < lastHealthy || now - lastHealthy >= grace;
    }
  }
  public static boolean hardStop(boolean moduleFault, boolean driverLost, boolean lowPower,
      boolean excessiveTilt, boolean autoOdometryLost) {
    return moduleFault || driverLost || lowPower || excessiveTilt || autoOdometryLost;
  }
}
