package frc.robot.sharks.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.DoubleArrayEntry;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import frc.robot.LimelightHelpers;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.sharks.Constants;

/** Limelight NetworkTables adapter. Requires Limelight OS 2026+ for {@code botpose_orb_wpiblue}. */
public class VisionIOReal implements VisionIO {
  private final AprilTagFieldLayout fieldLayout = AprilTagFieldLayout.loadField(Constants.Vision.CAMPO);
  private final NetworkTable table =
      NetworkTableInstance.getDefault().getTable(Constants.Vision.NOME_LIMELIGHT);
  private final DoubleArrayEntry megaTag1Entry = LimelightHelpers.getLimelightDoubleArrayEntry(
      Constants.Vision.NOME_LIMELIGHT, "botpose_wpiblue");
  private final DoubleArrayEntry megaTag2Entry = LimelightHelpers.getLimelightDoubleArrayEntry(
      Constants.Vision.NOME_LIMELIGHT, "botpose_orb_wpiblue");
  private final DoubleArraySubscriber targetEntry = table.getDoubleArrayTopic("t2d").subscribe(new double[0]);
  private final DoubleArraySubscriber rawDetectionsEntry =
      table.getDoubleArrayTopic("rawdetections").subscribe(new double[0]);
  private final NetworkTableEntry pipelineEntry = table.getEntry("getpipe");
  private final NetworkTableEntry heartbeat = table.getEntry("hb");
  private double ultimaTrocaPipeline = 0.0;
  private int requestedPipeline = -1;
  private int observedPipeline = -2;
  private double pipelineObservedAt = 0.0;

  @Override
  public void definirPipeline(int pipeline) {
    // Do not invalidate frames just because LB requests the already-active pipeline.
    if (requestedPipeline == pipeline && pipelineEntry.getDouble(-1.0) == pipeline) return;
    requestedPipeline = pipeline;
    ultimaTrocaPipeline = Timer.getFPGATimestamp();
    LimelightHelpers.setPipelineIndex(Constants.Vision.NOME_LIMELIGHT, pipeline);
  }

  @Override
  public void definirOrientacao(double yawGraus, double yawRateGrausPorSegundo) {

    LimelightHelpers.SetRobotOrientation(Constants.Vision.NOME_LIMELIGHT,
        yawGraus, yawRateGrausPorSegundo, 0, 0, 0, 0);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    var target = targetEntry.getAtomic();
    double[] t = target.value;
    boolean hasT2d = t.length >= 10;
    inputs.tx = hasT2d ? t[4] : table.getEntry("tx").getDouble(0.0);
    inputs.ty = hasT2d ? t[5] : table.getEntry("ty").getDouble(0.0);
    double now = Timer.getFPGATimestamp();
    double frameTime = heartbeat.getLastChange() / 1_000_000.0;
    boolean frameRecente = frameTime > 0.0
        && frameTime <= now + 0.10 && now - frameTime <= 1.0;
    double pipeline = pipelineEntry.getDouble(-1.0);
    inputs.pipelineAtual = Double.isFinite(pipeline) && pipeline == Math.rint(pipeline)
        && pipeline >= 0 && pipeline <= 9 ? (int) pipeline : -1;
    if (observedPipeline != inputs.pipelineAtual) {
      observedPipeline = inputs.pipelineAtual;
      pipelineObservedAt = now;
    }
    double published = target.timestamp / 1_000_000.0;
    // t2d supplies all target metrics atomically. Pipeline is still a separate NT topic.
    boolean targetFresh = hasT2d && published > ultimaTrocaPipeline + 0.05
        && published > pipelineObservedAt + 0.05
        && published <= now + 0.10 && now - published <= Constants.Vision.IDADE_MAXIMA_GAMEPIECE_S;
    boolean tvValid = hasT2d ? (frameRecente && targetFresh && t[0] >= 1.0)
        : (now - ultimaTrocaPipeline > 0.10 && now - pipelineObservedAt > 0.10
            && frameRecente && table.getEntry("tv").getDouble(0.0) >= 1.0);
    inputs.temAlvo = tvValid;
    inputs.areaGamepiece = hasT2d ? t[8] : table.getEntry("ta").getDouble(0.0);
    inputs.temAlvoGamepiece = inputs.temAlvo && inputs.pipelineAtual == 1
        && Double.isFinite(inputs.tx) && Double.isFinite(inputs.areaGamepiece)
        && inputs.areaGamepiece > 0.0 && inputs.areaGamepiece <= 100.0;
    var rawDetections = rawDetectionsEntry.getAtomic();
    double rawDetectionsPublished = rawDetections.timestamp / 1_000_000.0;
    boolean rawDetectionsFresh = inputs.temAlvoGamepiece
        && rawDetectionsPublished > ultimaTrocaPipeline
        && rawDetectionsPublished <= now + 0.10;
    inputs.rawDetectionsGamepiece = rawDetectionsFresh ? rawDetections.value : new double[0];

    // Leitura atômica: valores e timestamp pertencem à mesma publicação NT.
    var mt1 = megaTag1Entry.getAtomic();
    var mt2 = megaTag2Entry.getAtomic();
    inputs.rawBotposeMegaTag1 = mt1.value;
    inputs.rawBotposeMegaTag2 = mt2.value;
    inputs.rawTv = table.getEntry("tv").getDouble(0.0);
    inputs.rawTid = table.getEntry("tid").getDouble(-1.0);
    inputs.rawPublishAgeMegaTag1 = mt1.timestamp > 0 ? now - mt1.timestamp / 1_000_000.0 : -1.0;
    inputs.rawPublishAgeMegaTag2 = mt2.timestamp > 0 ? now - mt2.timestamp / 1_000_000.0 : -1.0;
    preencherPose(mt1, false, inputs);
    preencherPose(mt2, true, inputs);

    double id = hasT2d ? t[9] : table.getEntry("tid").getDouble(-1.0);
    inputs.aprilTagID = inputs.temAlvo && inputs.pipelineAtual == 0 && Double.isFinite(id)
        && id > 0 && id == Math.rint(id) && id <= Integer.MAX_VALUE ? (int) id : -1;
  }

  /** Parse through the same LimelightHelpers decoder used by the public MT1/MT2 API. */
  private void preencherPose(TimestampedDoubleArray frame, boolean megaTag2, VisionIOInputs inputs) {
    double[] dados = frame.value;
    var estimate = LimelightHelpers.parseBotPoseEstimate(frame, megaTag2);
    double timestamp = VisionTimestampUtil.timestampCaptura(frame.timestamp,
        dados.length > 6 ? dados[6] : Double.NaN, Timer.getFPGATimestamp(), 0.50);
    String status = "OK";
    if (inputs.pipelineAtual != 0) status = "WrongPipeline";
    else if (dados.length < 11) status = "MissingBotposeArray";
    else if (estimate == null) status = "InvalidPoseArray";
    else if (timestamp <= 0.0) status = "StaleOrInvalidTimestamp";
    else if (timestamp <= ultimaTrocaPipeline || timestamp <= pipelineObservedAt)
      status = "WaitingForNewPipelineFrame";
    else if (estimate.tagCount < 1) status = "NoPoseTags";
    if (megaTag2) inputs.statusMegaTag2 = status;
    else {
      inputs.statusMegaTag1 = status;
      inputs.idsValidosMegaTag1 = false;
      inputs.fiduciaisMegaTag1Disponiveis = false;
    }
    if (!status.equals("OK")) {
      if (megaTag2) {
        inputs.quantidadeTagsMegaTag2 = 0;
        inputs.distanciaMediaTagsMegaTag2 = 0.0;
        inputs.ambiguidadeMinimaMegaTag2 = 1.0;
        inputs.timestampMegaTag2 = 0.0;
        inputs.poseMegaTag2 = new Pose2d();
      } else {
        inputs.quantidadeTagsMegaTag1 = 0;
        inputs.distanciaMediaTagsMegaTag1 = 0.0;
        inputs.ambiguidadeMinimaMegaTag1 = 1.0;
        inputs.timestampMegaTag1 = 0.0;
        inputs.poseMegaTag1 = new Pose2d();
      }
      return;
    }
    Pose2d pose = estimate.pose;
    timestamp = estimate.timestampSeconds;
    int count = estimate.tagCount;
    double distance = estimate.avgTagDist;
    // Missing metadata is not the same as high ambiguity. Never invent fiducials.
    double ambiguity = -1.0;
    boolean complete = estimate.rawFiducials.length == count;
    boolean allIdsKnown = complete;
    for (var fiducial : estimate.rawFiducials) {
      allIdsKnown &= fiducial != null && fieldLayout.getTagPose(fiducial.id).isPresent();
      if (fiducial != null && Double.isFinite(fiducial.ambiguity) && fiducial.ambiguity >= 0.0) {
        ambiguity = ambiguity < 0 ? fiducial.ambiguity : Math.max(ambiguity, fiducial.ambiguity);
      }
    }
    if (!megaTag2) {
      inputs.fiduciaisMegaTag1Disponiveis = complete;
      inputs.idsValidosMegaTag1 = allIdsKnown;
    }
    if (megaTag2) {
      inputs.poseMegaTag2 = pose;
      inputs.timestampMegaTag2 = timestamp;
      inputs.quantidadeTagsMegaTag2 = count;
      inputs.distanciaMediaTagsMegaTag2 = distance;
      inputs.ambiguidadeMinimaMegaTag2 = ambiguity;
    } else {
      inputs.poseMegaTag1 = pose;
      inputs.timestampMegaTag1 = timestamp;
      inputs.quantidadeTagsMegaTag1 = count;
      inputs.distanciaMediaTagsMegaTag1 = distance;
      inputs.ambiguidadeMinimaMegaTag1 = ambiguity;
    }
  }
}
