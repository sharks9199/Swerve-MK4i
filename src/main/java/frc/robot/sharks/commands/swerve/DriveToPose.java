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
import frc.robot.sharks.subsystems.swerve.control.PoseCorrectionController;
import org.littletonrobotics.junction.Logger;

/** Corrige a pose final de um path com velocidade final zero, sem resetar a odometria. */
public final class DriveToPose extends Command {
  private final Drive drive;
  private final String pathName;
  private final Timer timer = new Timer();
  private Pose2d target;
  private int stableCycles;
  private boolean invalidMeasurement;
  public enum Outcome { RUNNING, SUCCESS, TIMEOUT, INVALID_PATH, INVALID_MEASUREMENT, SAFETY_BLOCKED, INTERRUPTED }
  private Outcome outcome = Outcome.INTERRUPTED;
  public Outcome getOutcome() { return outcome; }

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
    invalidMeasurement = false;
    outcome = Outcome.RUNNING;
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
    if (target == null || drive.isSafetyBlocked() || drive.isAutonomousFailed()
        || !DriverStation.isAutonomousEnabled()) {
      drive.stop();
      return;
    }
    Pose2d current = drive.getPose();
    ChassisSpeeds measured = drive.getChassisSpeeds();
    var result = PoseCorrectionController.calculate(current, target, measured);
    if (!Double.isFinite(result.positionErrorM()) || !Double.isFinite(result.headingErrorRad())
        || !Double.isFinite(measured.vxMetersPerSecond) || !Double.isFinite(measured.vyMetersPerSecond)
        || !Double.isFinite(measured.omegaRadiansPerSecond)) {
      invalidMeasurement = true;
      drive.stop();
      return;
    }
    stableCycles = result.settled() ? stableCycles + 1 : 0;
    drive.runVelocity(result.speeds());
    Logger.recordOutput("Autonomo/Correcao/ErroPosicaoM", result.positionErrorM());
    Logger.recordOutput("Autonomo/Correcao/ErroHeadingDeg", Math.toDegrees(result.headingErrorRad()));
    SmartDashboard.putNumber("Autonomo/Correcao/ErroPosicaoM", result.positionErrorM());
    SmartDashboard.putNumber("Autonomo/Correcao/ErroHeadingDeg", Math.toDegrees(result.headingErrorRad()));
  }

  @Override
  public boolean isFinished() {
    return target == null || invalidMeasurement || drive.isSafetyBlocked()
        || drive.isAutonomousFailed() || !DriverStation.isAutonomousEnabled()
        || stableCycles >= Autonomo.CORRECAO_CICLOS_ESTAVEIS
        || timer.hasElapsed(Autonomo.CORRECAO_TIMEOUT_S);
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    timer.stop();
    if (drive.isSafetyBlocked()) outcome = Outcome.SAFETY_BLOCKED;
    else if (interrupted || !DriverStation.isAutonomousEnabled() || drive.isAutonomousFailed()) outcome = Outcome.INTERRUPTED;
    else if (target == null) outcome = Outcome.INVALID_PATH;
    else if (invalidMeasurement) outcome = Outcome.INVALID_MEASUREMENT;
    else if (stableCycles >= Autonomo.CORRECAO_CICLOS_ESTAVEIS) outcome = Outcome.SUCCESS;
    else outcome = Outcome.TIMEOUT;
    publishStatus(outcome.name());
    if (outcome != Outcome.SUCCESS) {
      drive.failAutonomous(pathName + ": " + outcome.name());
      if (outcome != Outcome.INTERRUPTED) {
        DriverStation.reportWarning("Autonomo abortado: " + pathName + ": " + outcome.name(), false);
      }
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
