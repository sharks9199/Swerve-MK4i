package frc.robot.sharks.commands.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.sharks.Constants;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.subsystems.swerve.control.HeadingController;
import frc.robot.sharks.subsystems.swerve.control.SnapController;
import frc.robot.sharks.subsystems.swerve.control.TranslationSlewLimiter;

import java.util.function.DoubleSupplier;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/** Factory methods for swerve drivetrain commands. */
public final class SwerveCommands {
  private SwerveCommands() {}

  /**
   * Creates the field-relative teleoperated drive command.
   *
   * <p>Behavior:
   *
   * <ul>
   *   <li>Translation input is shaped by a {@link SnapController} and rate-limited centrally by Drive.
   *   <li>Manual rotation input has priority and disables heading hold.
   *   <li>Heading hold is active while {@code holdHeading} returns true and manual rotation is neutral.
   *   <li>When {@code holdHeading} returns false, heading hold is disabled.
   * </ul>
   *
   * @param drive the drive subsystem
   * @param headingController heading-hold controller
   * @param frenteTras forward/backward axis, in [-1, 1] (forward positive)
   * @param lateral left/right axis, in [-1, 1] (left positive)
   * @param rotacao rotation axis, in [-1, 1] (counterclockwise positive)
   * @return the drive command; it never finishes on its own
   */
  public static Command movimentacaoDrive(
      Drive drive,
      HeadingController headingController,
      DoubleSupplier frenteTras,
      DoubleSupplier lateral,
      DoubleSupplier rotacao, BooleanSupplier holdHeading) {
    SnapController inputProcessor = new SnapController();
    inputProcessor.publicarTuning();
    // Change driver reference only with sticks neutral; never surprise an operator in motion.
    final boolean[] robotRelativeFallback = {false};
    TranslationSlewLimiter translationLimiter =
        new TranslationSlewLimiter(
            Constants.Swerve.ACELERACAO_MAXIMA_MPS2, Constants.Swerve.PERIODO_CONTROLE_SEGUNDOS);
    SlewRateLimiter omegaLimiter =
        new SlewRateLimiter(Constants.Swerve.ACELERACAO_ANGULAR_MAXIMA_RAD_S2);

    return Commands.run(
            () -> {
              // O comando padrao pode ser agendado mesmo fora do teleop.
              if (!DriverStation.isTeleopEnabled()
                  || drive.isSafetyBlocked()
                  || !DriverStation.isJoystickConnected(Constants.Controles.PORTA_DRIVER)) {
                headingController.desativar();
                inputProcessor.reset();
                translationLimiter.reset(Translation2d.kZero);
                omegaLimiter.reset(0.0);
                SmartDashboard.putBoolean("HeadingTuning/Active", false);
                SmartDashboard.putBoolean("HeadingTuning/Requested", false);
                drive.stopImmediately(); // no steering hold outside Teleop or with invalid controls
                return;
              }

              double rawLongitudinal = frenteTras.getAsDouble();
              double rawLateral = lateral.getAsDouble();
              double rawRotation = rotacao.getAsDouble();

              if (!Double.isFinite(rawLongitudinal) || !Double.isFinite(rawLateral) || !Double.isFinite(rawRotation)) {
                headingController.desativar();
                inputProcessor.reset();
                translationLimiter.reset(Translation2d.kZero);
                omegaLimiter.reset(0.0);
                SmartDashboard.putBoolean("HeadingTuning/Active", false);
                SmartDashboard.putBoolean("HeadingTuning/Requested", false);
                drive.stopImmediately();
                return;
              }
              inputProcessor.atualizarTuning();
              Translation2d translation = inputProcessor.process(rawLongitudinal, rawLateral);
              boolean fieldAvailable = drive.isFieldHeadingAvailable();
              if (Math.hypot(rawLongitudinal, rawLateral) <= 0.07 && Math.abs(rawRotation) <= Constants.Swerve.DEADBAND_JOYSTICK) {
                robotRelativeFallback[0] = !fieldAvailable;
              }
              SmartDashboard.putBoolean("DriveTuning/RobotRelativeFallback", robotRelativeFallback[0]);
              boolean headingRequested = holdHeading.getAsBoolean() && fieldAvailable && !robotRelativeFallback[0];
              SmartDashboard.putBoolean("HeadingTuning/Requested", holdHeading.getAsBoolean());

              double rotationInput =
                  MathUtil.applyDeadband(rawRotation, Constants.Swerve.DEADBAND_JOYSTICK);
              boolean giroManual = Math.abs(rotationInput) > 1e-6;

              rotationInput = Math.copySign(rotationInput * rotationInput, rotationInput);

              double targetOmega;
              if (!headingRequested && headingController.estaAtivo()) omegaLimiter.reset(0.0);
              if (giroManual) {

                headingController.desativar();
                targetOmega = rotationInput * drive.getVelocidadeAngularMaximaAtual();
              } else if (!headingRequested) {

                headingController.desativar();
                targetOmega = 0.0;
              } else {

                if (!headingController.estaAtivo()) {
                  if (Double.isFinite(drive.getYawVelocityRadPerSec())
                      && Math.abs(drive.getYawVelocityRadPerSec()) <= headingController.getVelocityToleranceRadS()) {
                    headingController.segurarHeadingAtual(
                        drive.getHeading(), drive.getYawVelocityRadPerSec());
                  }
                }
                targetOmega =
                    headingController.estaAtivo()
                        ? headingController.calcular(drive.getHeading(), drive.getYawVelocityRadPerSec())
                        : 0.0;
              }

              Translation2d targetVelocity =
                  translation.times(fieldAvailable && !robotRelativeFallback[0] ? drive.getVelocidadeMaximaAtual()
                      : Math.min(0.75, drive.getVelocidadeMaximaAtual()));

              Translation2d velocity = translationLimiter.calculate(
                  targetVelocity, drive.getAceleracaoMaximaAtual());

              // Clamp immediately when slow mode reduces the allowed velocity.
              double limiteVelocidade = fieldAvailable && !robotRelativeFallback[0] ? drive.getVelocidadeMaximaAtual()
                  : Math.min(0.75, drive.getVelocidadeMaximaAtual());
              if (velocity.getNorm() > limiteVelocidade) {
                velocity = velocity.times(limiteVelocidade / velocity.getNorm());
                translationLimiter.reset(velocity);
              }
              double vx = velocity.getX();
              double vy = velocity.getY();
              double omega = omegaLimiter.calculate(targetOmega);
              // Evita exceder o modo lento ao trocar de perfil em movimento.
              omega = MathUtil.clamp(
                  omega,
                  -drive.getVelocidadeAngularMaximaAtual(),
                  drive.getVelocidadeAngularMaximaAtual());
              // Sincroniza o estado interno do limitador depois do clamp do modo lento.
              omegaLimiter.reset(omega);

              drive.runVelocity(
                  !robotRelativeFallback[0]
                      ? ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, drive.getRotation())
                      : new ChassisSpeeds(vx, vy, omega));

              headingController.atualizarDashboard(drive.getHeading(), omega, drive.getYawVelocityRadPerSec());

              Rotation2d ghostHeading =
                  headingController.estaAtivo()
                      ? headingController.getHeadingAlvo()
                      : drive.getHeading();
              Logger.recordOutput(
                  "HeadingController/Ghost",
                  new Pose2d(drive.getPose().getTranslation(), ghostHeading));

              SmartDashboard.putBoolean("DriveInput/GiroManual", giroManual);
              SmartDashboard.putNumber("DriveInput/Longitudinal", translation.getX());
              SmartDashboard.putNumber("DriveInput/Lateral", translation.getY());
              SmartDashboard.putNumber("DriveInput/VelocidadeComandadaMps", velocity.getNorm());
              SmartDashboard.putBoolean("Drive/ModoLentoAtivo", drive.isModoLentoAtivo());
              SmartDashboard.putNumber("Drive/VelocidadeMaximaMps", drive.getVelocidadeMaximaAtual());
              SmartDashboard.putNumber("Drive/AceleracaoMaximaMps2", drive.getAceleracaoMaximaAtual());
              SmartDashboard.putNumber("Drive/VelocidadeAngularMaximaRadS", drive.getVelocidadeAngularMaximaAtual());
            },
            drive)
        .finallyDo(
            interrupted -> {

              headingController.desativar();
              inputProcessor.reset();
              translationLimiter.reset(Translation2d.kZero);
              omegaLimiter.reset(0.0);
              SmartDashboard.putBoolean("HeadingTuning/Active", false);
              SmartDashboard.putBoolean("HeadingTuning/Requested", false);
              robotRelativeFallback[0] = false;
              SmartDashboard.putBoolean("DriveTuning/RobotRelativeFallback", false);
              drive.stop();
            });
  }
}
