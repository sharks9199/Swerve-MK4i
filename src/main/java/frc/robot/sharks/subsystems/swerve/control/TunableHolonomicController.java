package frc.robot.sharks.subsystems.swerve.control;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.controllers.PathFollowingController;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.sharks.Constants;

/**
 * PathPlanner holonomic controller wrapper whose translation and rotation PID gains can be updated
 * live from Elastic without recreating {@code AutoBuilder}.
 */
public final class TunableHolonomicController implements PathFollowingController {
  private double translationKP;
  private double translationKI;
  private double translationKD;
  private double rotationKP;
  private double rotationKI;
  private double rotationKD;

  private PPHolonomicDriveController delegate;
  private Pose2d lastPose = Pose2d.kZero;
  private ChassisSpeeds lastSpeeds = new ChassisSpeeds();
  private double lastPositionErrorM = 0.0;
  private double lastHeadingErrorDeg = 0.0;

  public TunableHolonomicController() {
    this(Constants.Autonomo.KP_TRANSLACAO, 0.0, 0.0, Constants.Autonomo.KP_ROTACAO, 0.0, 0.0);
  }

  public TunableHolonomicController(
      double translationKP,
      double translationKI,
      double translationKD,
      double rotationKP,
      double rotationKI,
      double rotationKD) {
    this.translationKP = translationKP;
    this.translationKI = translationKI;
    this.translationKD = translationKD;
    this.rotationKP = rotationKP;
    this.rotationKI = rotationKI;
    this.rotationKD = rotationKD;
    this.delegate = buildController();
  }

  private PPHolonomicDriveController buildController() {
    return new PPHolonomicDriveController(
        new PIDConstants(translationKP, translationKI, translationKD),
        new PIDConstants(rotationKP, rotationKI, rotationKD));
  }

  /** Updates gains only when at least one PID term changed, returning true if rebuilt. */
  public boolean updateGains(
      double translationKP,
      double translationKI,
      double translationKD,
      double rotationKP,
      double rotationKI,
      double rotationKD) {
    if (this.translationKP == translationKP
        && this.translationKI == translationKI
        && this.translationKD == translationKD
        && this.rotationKP == rotationKP
        && this.rotationKI == rotationKI
        && this.rotationKD == rotationKD) {
      return false;
    }
    this.translationKP = translationKP;
    this.translationKI = translationKI;
    this.translationKD = translationKD;
    this.rotationKP = rotationKP;
    this.rotationKI = rotationKI;
    this.rotationKD = rotationKD;
    delegate = buildController();
    delegate.reset(lastPose, lastSpeeds);
    return true;
  }

  @Override
  public ChassisSpeeds calculateRobotRelativeSpeeds(
      Pose2d currentPose, PathPlannerTrajectoryState targetState) {
    lastPose = currentPose;
    if (targetState != null && targetState.pose != null) {
      lastPositionErrorM =
          currentPose.getTranslation().getDistance(targetState.pose.getTranslation());
      lastHeadingErrorDeg =
          Math.toDegrees(
              MathUtil.angleModulus(
                  targetState.pose.getRotation().getRadians()
                      - currentPose.getRotation().getRadians()));
    }
    return delegate.calculateRobotRelativeSpeeds(currentPose, targetState);
  }

  @Override
  public void reset(Pose2d currentPose, ChassisSpeeds currentSpeeds) {
    lastPose = currentPose != null ? currentPose : Pose2d.kZero;
    lastSpeeds = currentSpeeds != null ? currentSpeeds : new ChassisSpeeds();
    lastPositionErrorM = 0.0;
    lastHeadingErrorDeg = 0.0;
    delegate.reset(lastPose, lastSpeeds);
  }

  @Override
  public boolean isHolonomic() {
    return delegate.isHolonomic();
  }

  public double getLastPositionErrorM() {
    return lastPositionErrorM;
  }

  public double getLastHeadingErrorDeg() {
    return lastHeadingErrorDeg;
  }
}
