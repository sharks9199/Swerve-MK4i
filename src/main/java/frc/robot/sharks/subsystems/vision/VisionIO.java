package frc.robot.sharks.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import org.littletonrobotics.junction.AutoLog;

/** Hardware abstraction for the AprilTag camera (Limelight). */
public interface VisionIO {

  /** Vision inputs logged by AdvantageKit. */
  @AutoLog
  class VisionIOInputs {

    public boolean temAlvo = false;
    public boolean temAlvoGamepiece = false;
    public int pipelineAtual = 0; // Compatibilidade com logs antigos; REAL informa -1 se desconhecido.
    public int aprilTagID = -1;
    public double tx = 0.0;
    public double ty = 0.0;
    public double areaGamepiece = 0.0;
    public double[] rawDetectionsGamepiece = new double[0];

    public double[] rawBotposeMegaTag1 = new double[0];
    public double[] rawBotposeMegaTag2 = new double[0];
    public double rawTv = 0.0;
    public double rawTid = -1.0;
    public double rawPublishAgeMegaTag1 = -1.0;
    public double rawPublishAgeMegaTag2 = -1.0;

    public boolean idsValidosMegaTag1 = false;
    public boolean fiduciaisMegaTag1Disponiveis = false;
    public String statusMegaTag1 = "NotReported";
    public String statusMegaTag2 = "NotReported";

    public int quantidadeTagsMegaTag1 = 0;
    public double distanciaMediaTagsMegaTag1 = 0.0;
    public double ambiguidadeMinimaMegaTag1 = 1.0;
    public Pose2d poseMegaTag1 = new Pose2d();
    public double timestampMegaTag1 = 0.0;

    public int quantidadeTagsMegaTag2 = 0;
    public double distanciaMediaTagsMegaTag2 = 0.0;
    public double ambiguidadeMinimaMegaTag2 = 1.0;
    public Pose2d poseMegaTag2 = new Pose2d();
    public double timestampMegaTag2 = 0.0;
  }

  /** Refreshes the given inputs with the latest camera data. */
  default void updateInputs(VisionIOInputs inputs) {}

  /** Selects the camera pipeline. */
  default void definirPipeline(int pipeline) {}

  /**
   * Sends the robot orientation to the camera (required by MegaTag 2).
   *
   * @param yawGraus robot yaw, in degrees
   * @param yawRateGrausPorSegundo robot yaw rate, in degrees per second
   */
  default void definirOrientacao(double yawGraus, double yawRateGrausPorSegundo) {}
}



