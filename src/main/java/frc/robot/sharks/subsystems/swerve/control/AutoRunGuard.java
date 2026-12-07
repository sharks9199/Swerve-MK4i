package frc.robot.sharks.subsystems.swerve.control;

/** Latches the first autonomous failure until a new autonomous run starts. */
public final class AutoRunGuard {
  private String failure = "";
  public void reset() { failure = ""; }
  public void fail(String reason) {
    if (!failed()) failure = reason == null || reason.isBlank() ? "UnknownFailure" : reason;
  }
  public boolean failed() { return !failure.isEmpty(); }
  public String reason() { return failure; }
}
