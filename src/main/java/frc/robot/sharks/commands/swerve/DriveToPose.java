package frc.robot.sharks.commands.swerve;

import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.sharks.Constants.Autonomo;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.subsystems.swerve.control.AutoTuning;
import frc.robot.sharks.subsystems.swerve.control.PoseCorrectionController;
import org.littletonrobotics.junction.Logger;

/** Corrige a pose final de um path com velocidade final zero, sem resetar a odometria. */
public final class DriveToPose extends Command {
  private final Drive drive;
  private final String pathName;
  private final Timer timer = new Timer();
  private Pose2d target;
  private int stableCycles;
  private double timeoutSeconds = Autonomo.CORRECAO_TIMEOUT_S;

  public DriveToPose(Drive drive, String pathName) {
    this.drive = drive;
    this.pathName = pathName;
    addRequirements(drive);
    setName("Corrigir " + pathName);
  }

  @Override
  public void initialize() {
    target = null;
    stableCycles = 0;
    timeoutSeconds = AutoTuning.lerDoDashboard().correcaoTimeoutS();
    timer.restart();
    drive.stop();
    publishStatus("Iniciando");
    try {
      // Usar o mesmo path e a mesma transformacao de alianca do seguidor.
      PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
      if (Math.abs(path.getGoalEndState().velocityMPS()) > 1e-6) {
        throw new IllegalArgumentException("Correcao final exige velocidade final zero");
      }
      if (!path.preventFlipping && DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
          == DriverStation.Alliance.Red) {
        path = path.flipPath();
      }
      var poses = path.getPathPoses();
      target = new Pose2d(poses.get(poses.size() - 1).getTranslation(), path.getGoalEndState().rotation());
      if (!Double.isFinite(target.getX()) || !Double.isFinite(target.getY())
          || !Double.isFinite(target.getRotation().getRadians())) {
        target = null;
        throw new IllegalArgumentException("Pose final invalida");
      }
      drive.publicarAlvoCorrecao(target);
      publishStatus("Corrigindo");
    } catch (Exception ex) {
      target = null;
      DriverStation.reportError("Falha ao carregar pose final de " + pathName + ": " + ex.getMessage(), false);
      publishStatus("Path invalido");
    }
  }

  @Override
  public void execute() {
    if (target == null || drive.isSafetyBlocked() || !DriverStation.isAutonomousEnabled()) {
      drive.stop();
      return;
    }
    Pose2d current = drive.getPose();
    ChassisSpeeds measured = drive.getChassisSpeeds();
    var settings = AutoTuning.lerDoDashboard();
    timeoutSeconds = settings.correcaoTimeoutS();
    var result = PoseCorrectionController.calculate(
        current, target, measured, settings.toCorrecaoConfig());
    stableCycles = result.settled() ? stableCycles + 1 : 0;
    drive.runVelocity(result.speeds());
    Logger.recordOutput("Autonomo/Correcao/ErroPosicaoM", result.positionErrorM());
    Logger.recordOutput("Autonomo/Correcao/ErroHeadingDeg", Math.toDegrees(result.headingErrorRad()));
    SmartDashboard.putNumber("Autonomo/Correcao/ErroPosicaoM", result.positionErrorM());
    SmartDashboard.putNumber("Autonomo/Correcao/ErroHeadingDeg", Math.toDegrees(result.headingErrorRad()));
  }

  @Override
  public boolean isFinished() {
    return target == null || drive.isSafetyBlocked() || !DriverStation.isAutonomousEnabled()
        || stableCycles >= Autonomo.CORRECAO_CICLOS_ESTAVEIS
        || timer.hasElapsed(timeoutSeconds);
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    timer.stop();
    if (interrupted || drive.isSafetyBlocked() || !DriverStation.isAutonomousEnabled()) {
      publishStatus("Interrompido");
    } else if (target == null) {
      publishStatus("Path invalido");
    } else if (stableCycles >= Autonomo.CORRECAO_CICLOS_ESTAVEIS) {
      publishStatus("Pose atingida");
    } else {
      publishStatus("Timeout");
      DriverStation.reportWarning("Correcao final excedeu o tempo em " + pathName, false);
    }
  }

  private void publishStatus(String status) {
    SmartDashboard.putString("Autonomo/Correcao/Path", pathName);
    SmartDashboard.putString("Autonomo/Correcao/Status", status);
    Logger.recordOutput("Autonomo/Correcao/Path", pathName);
    Logger.recordOutput("Autonomo/Correcao/Status", status);
    Logger.recordOutput("Autonomo/Correcao/" + pathName + "/Status", status);
  }
}
