package frc.robot.sharks.subsystems.swerve.control;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.sharks.Constants.Autonomo;

/** Controlador holonomico de baixa velocidade para estabilizar a pose no fim do path. */
public final class PoseCorrectionController {
  private PoseCorrectionController() {}

  public record Result(ChassisSpeeds speeds, double positionErrorM, double headingErrorRad,
      boolean settled) {}

  public static Result calculate(Pose2d current, Pose2d target, ChassisSpeeds measured) {
    Translation2d error = target.getTranslation().minus(current.getTranslation());
    double distance = error.getNorm();
    double headingError = MathUtil.angleModulus(target.getRotation().getRadians()
        - current.getRotation().getRadians());
    double measuredSpeed = Math.hypot(measured.vxMetersPerSecond, measured.vyMetersPerSecond);
    if (!Double.isFinite(distance) || !Double.isFinite(headingError)
        || !Double.isFinite(measuredSpeed) || !Double.isFinite(measured.omegaRadiansPerSecond)) {
      return new Result(new ChassisSpeeds(), distance, headingError, false);
    }

    boolean positionOk = distance <= Autonomo.CORRECAO_TOLERANCIA_M;
    boolean rotationOk = Math.abs(headingError) <= Autonomo.CORRECAO_TOLERANCIA_RAD;
    boolean settled = positionOk && rotationOk
        && measuredSpeed <= Autonomo.CORRECAO_TOLERANCIA_MPS
        && Math.abs(measured.omegaRadiansPerSecond) <= Autonomo.CORRECAO_TOLERANCIA_OMEGA_RAD_S;

    Translation2d fieldVelocity = positionOk ? Translation2d.kZero
        : error.times(Math.min(Autonomo.CORRECAO_KP_TRANSLACAO, Autonomo.CORRECAO_MAX_MPS / distance));
    double omega = rotationOk ? 0.0 : MathUtil.clamp(headingError * Autonomo.CORRECAO_KP_ROTACAO,
        -Autonomo.CORRECAO_MAX_OMEGA_RAD_S, Autonomo.CORRECAO_MAX_OMEGA_RAD_S);
    return new Result(ChassisSpeeds.fromFieldRelativeSpeeds(fieldVelocity.getX(), fieldVelocity.getY(),
        omega, current.getRotation()), distance, headingError, settled);
  }
}
