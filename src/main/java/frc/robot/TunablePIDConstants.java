package frc.robot;

import com.ctre.phoenix6.configs.Slot0Configs;
import frc.robot.sharks.Constants;


public final class TunablePIDConstants {

  /**
   * Trava de competicao: com {@code false} nenhum valor e lido da rede e os ganhos compilados
   * permanecem fixos. Deixe {@code true} durante ajustes e mude para {@code false} no evento.
   */
  public static final boolean TUNING_HABILITADO = true;

  // ==================== SWERVE ====================

  /** Velocidade da roda (Phoenix Slot0 do motor de tracao). Unidade: volts por rotacao/s da roda. */
  public static final TunablePID SWERVE_DRIVE = deSlot("Swerve/Drive", Constants.Swerve.GANHOS_TRACAO);

  /** Posicao de direcao (Phoenix Slot0 do motor de direcao). */
  public static final TunablePID SWERVE_STEER = deSlot("Swerve/Steer", Constants.Swerve.GANHOS_DIRECAO);

  /** PID de velocidade dos modulos simulados (o kV do modelo e calculado a partir do motor). */
  public static final TunablePID SIM_DRIVE = new TunablePID("Sim/Drive", 0.05, 0.0, 0.0);

  /** PID de posicao de direcao dos modulos simulados. */
  public static final TunablePID SIM_STEER = new TunablePID("Sim/Steer", 8.0, 0.0, 0.0);

  // ==================== VISAO ====================

  /** Giro para seguir a gamepiece (entrada: tx em graus, saida: rad/s). */
  public static final TunablePID GAMEPIECE = new TunablePID("Vision/Gamepiece", 1.00, 0.0, 0.45);

  /** Alinhamento angular com AprilTag (entrada: tx em graus, saida: rad/s). */
  public static final TunablePID APRILTAG_ALIGN =
      new TunablePID("Vision/AprilTagAlign", Constants.Seguranca.ALINHAMENTO_KP, 0.0, 0.0);

  // ==================== SUBSISTEMAS (reservados) ====================

  public static final TunablePID ELEVATOR = new TunablePID("Elevator", 0, 0, 0, 0, 0, 0, 0);
  public static final TunablePID INTAKE = new TunablePID("Intake", 0, 0, 0, 0, 0, 0, 0);
  public static final TunablePID ARM = new TunablePID("Arm", 0, 0, 0, 0, 0, 0, 0);
  public static final TunablePID WRIST = new TunablePID("Wrist", 0, 0, 0, 0, 0, 0, 0);
  public static final TunablePID FEEDER = new TunablePID("Feeder", 0, 0, 0, 0, 0, 0, 0);
  public static final TunablePID SHOOTER = new TunablePID("Shooter", 0, 0, 0, 0, 0, 0, 0);
  public static final TunablePID CLIMBER = new TunablePID("Climber", 0, 0, 0, 0, 0, 0, 0);

  private static TunablePID deSlot(String nome, Slot0Configs s) {
    return new TunablePID(nome, s.kP, s.kI, s.kD, s.kS, s.kV, s.kA, s.kG);
  }

  private TunablePIDConstants() {}
}
