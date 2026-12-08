
package frc.robot.sharks.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.function.BooleanSupplier;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.sharks.Constants;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.subsystems.swerve.control.AutoTuning;

import org.littletonrobotics.junction.Logger;

/** Reads AprilTag poses and fuses validated vision measurements into Drive odometry. */
public class Vision extends SubsystemBase {

  /** Limelight pipeline index configured for AprilTag detection. */
  private static final int PIPELINE_APRILTAG = 0;

  /** Limelight pipeline index configured for Game Piece detection. */
  private static final int PIPELINE_GAMEPIECE = 1;

  /** Minimum number of tags required to accept a measurement. */
  private static final int TAGS_MINIMAS = 1;

  private final AprilTagFieldLayout fieldLayout =
      AprilTagFieldLayout.loadField(Constants.Vision.CAMPO);
  private final Drive drive;
  private final VisionIO io;
  private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();

  private boolean trackingGamepiece = false;
  private BooleanSupplier relocalizationPermission = () -> false;
  private boolean relocalizationPending = false;
  private int relocalizationRequests = 0;
  private String relocalizationStatus = "Idle";
  private double relocalizationRequestedAt = 0.0;
  private double stationarySince = Double.NaN;
  private double lastRelocalizationTimestamp = -1.0;
  private double lastRelocalizationReset = -1.0;
  private boolean consensusIncludesHeading = false;
  private final VisionRelocalizationConsensus consensus = new VisionRelocalizationConsensus();

  /** Timestamp of the last accepted measurement; prevents fusing the same frame twice. */
  private double ultimoTimestampAceito = -1.0;
  private double lastYawFusionTimestamp = -1.0;
  private int yawFusionCount = 0;

  /**
   * Creates the vision subsystem and selects the AprilTag pipeline.
   *
   * @param drive the drive subsystem that receives vision measurements
   * @param io camera hardware abstraction
   */
  public Vision(Drive drive, VisionIO io) {
    this.drive = drive;
    this.io = io;
    io.definirPipeline(PIPELINE_APRILTAG);
    AutoTuning.publicarDefaults();
    SmartDashboard.setDefaultNumber("VisionTuning/XYScale", 1.0);
    SmartDashboard.setDefaultNumber("VisionTuning/YawSigmaSingleDeg", 10.0);
    SmartDashboard.setDefaultNumber("VisionTuning/YawSigmaMultiDeg", 4.0);
  }

  @Override
  public void periodic() {

    io.definirOrientacao(
        drive.getHeading().getDegrees(), Math.toDegrees(drive.getYawVelocityRadPerSec()));
    io.updateInputs(inputs);
    Logger.processInputs("Vision/Limelight", inputs);

    // Game Piece tracking telemetry.
    Logger.recordOutput("Vision/PipelineAtual", inputs.pipelineAtual);
    Logger.recordOutput("Vision/Gamepiece/Tracking", trackingGamepiece);
    Logger.recordOutput("Vision/Gamepiece/HasTarget", hasTarget());
    Logger.recordOutput("Vision/Gamepiece/Tx", getTx());

    Logger.recordOutput("Vision/AprilTag/Visible", inputs.pipelineAtual == PIPELINE_APRILTAG && inputs.temAlvo);
    Logger.recordOutput("Vision/AprilTag/ID", inputs.aprilTagID);
    Logger.recordOutput("Vision/MegaTag1/TagCount", inputs.quantidadeTagsMegaTag1);
    Logger.recordOutput("Vision/MegaTag2/TagCount", inputs.quantidadeTagsMegaTag2);
    Logger.recordOutput("Vision/MegaTag1/DistanceMeters", inputs.distanciaMediaTagsMegaTag1);
    Logger.recordOutput("Vision/MegaTag2/DistanceMeters", inputs.distanciaMediaTagsMegaTag2);
    // Keep actual NT arrays even when VisionIO rejects a frame.
    Logger.recordOutput("Vision/MegaTag1/RawArray", inputs.rawBotposeMegaTag1);
    Logger.recordOutput("Vision/MegaTag2/RawArray", inputs.rawBotposeMegaTag2);
    Logger.recordOutput("Vision/MegaTag1/PublishAgeSeconds", inputs.rawPublishAgeMegaTag1);
    Logger.recordOutput("Vision/MegaTag2/PublishAgeSeconds", inputs.rawPublishAgeMegaTag2);
    Logger.recordOutput("Vision/MegaTag1/Ambiguity", inputs.ambiguidadeMinimaMegaTag1);
    Logger.recordOutput("Vision/MegaTag1/RawPose", inputs.poseMegaTag1);
    SmartDashboard.putNumber("Vision/TV", inputs.rawTv);
    SmartDashboard.putNumber("Vision/TID", inputs.rawTid);
    SmartDashboard.putNumber("Vision/MT1ArrayLength", inputs.rawBotposeMegaTag1.length);
    SmartDashboard.putNumber("Vision/MT1RawTagCount", inputs.rawBotposeMegaTag1.length > 7 ? inputs.rawBotposeMegaTag1[7] : -1);
    SmartDashboard.putString("Vision/MT1IOStatus", inputs.statusMegaTag1);
    SmartDashboard.putString("Vision/MT2IOStatus", inputs.statusMegaTag2);
    SmartDashboard.putBoolean("Vision/MT1FiducialsAvailable", inputs.fiduciaisMegaTag1Disponiveis);
    SmartDashboard.putNumber("Vision/MT1Ambiguity", inputs.ambiguidadeMinimaMegaTag1);
    SmartDashboard.putNumber("Vision/MT1X", inputs.poseMegaTag1.getX());
    SmartDashboard.putNumber("Vision/MT1Y", inputs.poseMegaTag1.getY());
    Logger.recordOutput("Vision/MegaTag2/RawPose", inputs.poseMegaTag2);

    String mt1 = rejectionReason(inputs.poseMegaTag1, inputs.timestampMegaTag1,
        inputs.quantidadeTagsMegaTag1, inputs.distanciaMediaTagsMegaTag1,
        inputs.ambiguidadeMinimaMegaTag1, false);
    String mt2 = rejectionReason(inputs.poseMegaTag2, inputs.timestampMegaTag2,
        inputs.quantidadeTagsMegaTag2, inputs.distanciaMediaTagsMegaTag2,
        inputs.ambiguidadeMinimaMegaTag2, true);
    if (mt1.equals("NoPoseTags") && !inputs.statusMegaTag1.equals("NotReported"))
      mt1 = inputs.statusMegaTag1;
    if (mt2.equals("NoPoseTags") && !inputs.statusMegaTag2.equals("NotReported"))
      mt2 = inputs.statusMegaTag2;
    Logger.recordOutput("Vision/MegaTag1/RejectionReason", mt1);
    Logger.recordOutput("Vision/MegaTag2/RejectionReason", mt2);

    if (relocalizationPending) {
      boolean accepted = processRelocalization();
      publishRelocalization();
      if (accepted) {
        publishResult(true, consensusIncludesHeading ? "MegaTag1-Relocalization"
            : "MegaTag1-TranslationReset", "None");
        return;
      }
      // A pending LB request must not suspend ordinary vision fusion.
      // Its separate status remains visible even if a normal measurement is accepted.
    } else {
      publishRelocalization();
    }

    if (trackingGamepiece || inputs.pipelineAtual != PIPELINE_APRILTAG) {
      publishResult(false, "None", trackingGamepiece ? "GamepieceTracking" : "WrongPipeline");
      return;
    }

    if (DriverStation.isAutonomousEnabled() && !AutoTuning.usarVisaoNoAuto()) {
      publishResult(false, "None", "DisabledInAutoTuning");
      return;
    }

    // Prefer independent MT1 yaw on every accepted frame with reliable heading, even at distance.
    // MT2 uses supplied robot yaw, so it is only an XY fallback. Never fuse both copies of a frame.
    boolean mt1Close = mt1.equals("None") && isDirectDistance(inputs.distanciaMediaTagsMegaTag1);
    boolean mt1Heading = mt1.equals("None") && trustedMt1Heading();
    if (VisionFusionPolicy.preferMegaTag1(mt1.equals("None"), mt1Close, mt1Heading, mt2.equals("None"))) {
      int tags = inputs.quantidadeTagsMegaTag1;
      @SuppressWarnings("unused")
      double distance = inputs.distanciaMediaTagsMegaTag1;
      double sigmaXY = mt1Close
          ? (tags >= 2 ? Constants.Vision.FUSAO_DIRETA_XY_MULTIPLAS_TAGS_M
              : Constants.Vision.FUSAO_DIRETA_XY_TAG_UNICA_M)
          : (tags >= 2 ? Constants.Vision.MT1_DESVIO_XY_MULTIPLAS_TAGS_METROS
              : Constants.Vision.MT1_DESVIO_XY_TAG_UNICA_METROS);
      // Missing/ambiguous fiducials can aid XY, but must never establish field yaw.
      boolean headingTrusted = mt1Heading;
      double sigmaTheta = headingTrusted
          ? Math.toRadians(tags >= 2 ? tuning("YawSigmaMultiDeg", 4.0, 2.0, 30.0)
              : tuning("YawSigmaSingleDeg", 10.0, 5.0, 45.0))
          : Constants.Vision.MT2_DESVIO_THETA_RAD;
      fuse(inputs.poseMegaTag1, inputs.timestampMegaTag1, sigmaXY, sigmaTheta,
          mt1Close ? "MegaTag1-Direct" : "MegaTag1");
    } else if (mt2.equals("None")) {
      double sigmaXY = inputs.quantidadeTagsMegaTag2 >= 2
          ? Constants.Vision.MT2_DESVIO_XY_MULTIPLAS_TAGS_METROS
          : Constants.Vision.MT2_DESVIO_XY_TAG_UNICA_METROS;
      fuse(inputs.poseMegaTag2, inputs.timestampMegaTag2, sigmaXY,
          Constants.Vision.MT2_DESVIO_THETA_RAD, "MegaTag2");
    } else {
      publishResult(false, "None", "MT2: " + mt2 + " | MT1: " + mt1);
    }
  }

  private boolean trustedMt1Heading() {
    return VisionFusionPolicy.trustedHeading(inputs.idsValidosMegaTag1, inputs.quantidadeTagsMegaTag1,
        inputs.distanciaMediaTagsMegaTag1, inputs.ambiguidadeMinimaMegaTag1,
        Constants.Vision.DISTANCIA_MAXIMA_TAG_UNICA_HEADING_METROS,
        Constants.Vision.AMBIGUIDADE_MAXIMA_TAG_UNICA_HEADING);
  }

  private static double tuning(String key, double fallback, double min, double max) {
    double value = SmartDashboard.getNumber("VisionTuning/" + key, fallback);
    return Double.isFinite(value) ? edu.wpi.first.math.MathUtil.clamp(value, min, max) : fallback;
  }

  private void fuse(Pose2d pose, double timestamp, double sigmaXY, double sigmaTheta, String source) {
    sigmaXY *= tuning("XYScale", 1.0, 0.5, 5.0);
    Pose2d before = drive.getPose();
    drive.adicionarMedicaoVisao(pose, timestamp, sigmaXY, sigmaXY, sigmaTheta);
    ultimoTimestampAceito = timestamp;
    Logger.recordOutput("Vision/Fusion/PoseBefore", before);
    Logger.recordOutput("Vision/Fusion/PoseAfter", drive.getPose());
    Logger.recordOutput("Vision/Fusion/SigmaXY", sigmaXY);
    Logger.recordOutput("Vision/Fusion/SigmaTheta", sigmaTheta);
    SmartDashboard.putNumber("VisionTuning/AppliedSigmaXYM", sigmaXY);
    SmartDashboard.putNumber("VisionTuning/AppliedSigmaYawDeg", Math.toDegrees(sigmaTheta));
    SmartDashboard.putNumber("VisionTuning/YawCorrectionDeg", drive.getHeading().minus(before.getRotation()).getDegrees());
    SmartDashboard.putNumber("VisionTuning/CameraYawDeg", pose.getRotation().getDegrees());
    SmartDashboard.putNumber("VisionTuning/EstimatedYawDeg", drive.getHeading().getDegrees());
    boolean yawFused = sigmaTheta < 1000.0;
    if (yawFused) { lastYawFusionTimestamp = timestamp; yawFusionCount++; }
    SmartDashboard.putBoolean("VisionTuning/YawFused", yawFused);
    publishResult(true, source, "None");
  }

  static boolean isDirectDistance(double distance) {
    return Double.isFinite(distance) && distance > 0.0
        && distance <= Constants.Vision.DISTANCIA_FUSAO_DIRETA_M;
  }

  static boolean knownGoodAmbiguity(double ambiguity, double limit) {
    return Double.isFinite(ambiguity) && ambiguity >= 0.0 && ambiguity <= limit;
  }

  static boolean translationAmbiguityAllowed(double ambiguity) {
    return ambiguity == -1.0 || knownGoodAmbiguity(ambiguity,
        Constants.Vision.AMBIGUIDADE_MAXIMA_TRANSLACAO);
  }

  private void publishResult(boolean accepted, String source, String reason) {
    Logger.recordOutput("Vision/Accepted", accepted);
    Logger.recordOutput("Vision/AcceptedSource", source);
    Logger.recordOutput("Vision/RejectionReason", reason);
    SmartDashboard.putString("Vision/RejectionReason", reason);
    SmartDashboard.putString("Vision/AcceptedSource", source);
    SmartDashboard.putBoolean("Vision/Accepted", accepted);
    if (!accepted) SmartDashboard.putBoolean("VisionTuning/YawFused", false);
    SmartDashboard.putNumber("VisionTuning/YawFusionCount", yawFusionCount);
    SmartDashboard.putNumber("VisionTuning/LastYawAgeS", lastYawFusionTimestamp < 0 ? -1.0
        : Math.max(0.0, Timer.getFPGATimestamp() - lastYawFusionTimestamp));
    SmartDashboard.putNumber("VisionTuning/EstimatedYawDeg", drive.getHeading().getDegrees());
  }

  private void publishRelocalization() {
    Logger.recordOutput("Vision/Relocalization/Pending", relocalizationPending);
    Logger.recordOutput("Vision/Relocalization/Status", relocalizationStatus);
    Logger.recordOutput("Vision/Relocalization/Frames", consensus.count());
    Logger.recordOutput("Vision/Relocalization/LastResetTimestamp", lastRelocalizationReset);
    Logger.recordOutput("Vision/Relocalization/Requests", relocalizationRequests);
    SmartDashboard.putNumber("Vision/LBRequests", relocalizationRequests);
    SmartDashboard.putString("Vision/RelocalizationStatus", relocalizationStatus);
    SmartDashboard.putNumber("Vision/RelocalizationFrames", consensus.count());
    SmartDashboard.putBoolean("Vision/RelocalizationPending", relocalizationPending);
    SmartDashboard.putBoolean("Vision/RelocalizationIncludesHeading", consensusIncludesHeading);
  }

  /** Common camera checks; intentionally independent of the odometry position. */
  private String cameraRejection(Pose2d pose, double timestamp, int tags, double distance) {
    if (DriverStation.isEStopped()) return "EStopped";
    if (trackingGamepiece || inputs.pipelineAtual != PIPELINE_APRILTAG) return "WrongPipeline";
    if (tags < TAGS_MINIMAS) return "NoPoseTags";
    if (!Double.isFinite(timestamp) || timestamp <= 0.0) return "InvalidTimestamp";
    if (pose == null || !Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getRotation().getRadians())) return "InvalidPose";
    if (pose.getX() < 0.0 || pose.getX() > fieldLayout.getFieldLength()
        || pose.getY() < 0.0 || pose.getY() > fieldLayout.getFieldWidth()) return "OutsideField";
    if (!Double.isFinite(distance) || distance <= 0.0
        || distance > Constants.Vision.DISTANCIA_MAXIMA_VISAO_METROS) return "TagDistance";
    return "None";
  }

  /** Nearby observations may correct even a badly initialized odometry. Distant ones keep the innovation gate. */
  private String rejectionReason(Pose2d pose, double timestamp, int tags,
      double distance, double ambiguity, boolean megaTag2) {
    String reason = cameraRejection(pose, timestamp, tags, distance);
    if (!reason.equals("None")) return reason;
    if (timestamp <= ultimoTimestampAceito) return "DuplicateOrOldFrame";
    if (!megaTag2 && inputs.fiduciaisMegaTag1Disponiveis && !inputs.idsValidosMegaTag1)
      return "UnknownFiducial";
    // Ambiguity affects heading confidence, not necessarily the XY measurement.
    if (!megaTag2 && tags == 1 && !translationAmbiguityAllowed(ambiguity)) return "SingleTagAmbiguity";
    if (!megaTag2 && tags == 1 && !isDirectDistance(distance)
        && !knownGoodAmbiguity(ambiguity, Constants.Vision.AMBIGUIDADE_MAXIMA_TAG_UNICA_HEADING))
      return "SingleTagAmbiguityFar";
    double yawRate = drive.getYawVelocityRadPerSec();
    if (!Double.isFinite(yawRate) || Math.abs(yawRate)
        > Constants.Vision.VELOCIDADE_ANGULAR_MAXIMA_PARA_VISAO_RAD_S) return "YawRate";
    var historical = drive.getPoseAtTimestamp(timestamp);
    if (historical.isEmpty()) return "NoOdometryAtTimestamp";
    if (!megaTag2 && isDirectDistance(distance)) return "None";
    double error = pose.getTranslation().getDistance(historical.get().getTranslation());
    double tolerance = Math.max(1.0, distance * (tags >= 2 ? 1.5 : 1.0));
    if (error > tolerance) return "OdometryInnovationTooLarge";
    return "None";
  }

  public void setRelocalizationPermission(BooleanSupplier permission) {
    relocalizationPermission = permission;
  }

  /** Explicit stationary reset is allowed in teleop and disabled bench tests, never auto or enabled test. */
  public static boolean isRelocalizationModeAllowed() {
    return !DriverStation.isEStopped()
        && (DriverStation.isDisabled() || DriverStation.isTeleopEnabled());
  }

  /** LB arms a one-shot, stationary absolute reset; no movement command is issued. */
  public void requestRelocalization() {
    relocalizationRequests++;
    if (Constants.MODO_ATUAL != Constants.Mode.REAL || !isRelocalizationModeAllowed()) {
      relocalizationStatus = "RequestBlockedRobotMode";
      return;
    }
    disableGamepieceTracking();
    relocalizationRequestedAt = Timer.getFPGATimestamp();
    relocalizationPending = true;
    stationarySince = Double.NaN;
    lastRelocalizationTimestamp = -1.0;
    consensus.reset();
    consensusIncludesHeading = false;
    relocalizationStatus = "WaitingForFreshAprilTag";
  }

  private void cancelRelocalization(String reason) {
    relocalizationPending = false;
    consensus.reset();
    stationarySince = Double.NaN;
    relocalizationStatus = reason;
  }

  private boolean processRelocalization() {
    double now = Timer.getFPGATimestamp();
    if (!isRelocalizationModeAllowed()) {
      cancelRelocalization("CancelledRobotMode");
      return false;
    }
    if (now - relocalizationRequestedAt > Constants.Vision.RELOCALIZACAO_TIMEOUT_S) {
      cancelRelocalization("Timeout: " + relocalizationStatus);
      return false;
    }
    var speed = drive.getChassisSpeeds();
    double translationSpeed = Math.hypot(speed.vxMetersPerSecond, speed.vyMetersPerSecond);
    double yawRate = Math.abs(drive.getYawVelocityRadPerSec());
    double omega = Math.abs(speed.omegaRadiansPerSecond);
    boolean permission = relocalizationPermission.getAsBoolean();
    Logger.recordOutput("Vision/Relocalization/Permission", permission);
    Logger.recordOutput("Vision/Relocalization/MeasuredSpeedMps", translationSpeed);
    Logger.recordOutput("Vision/Relocalization/MeasuredOmegaRadSec", omega);
    Logger.recordOutput("Vision/Relocalization/YawRateRadSec", yawRate);
    if (!permission || !Double.isFinite(translationSpeed)
        || !Double.isFinite(yawRate) || !Double.isFinite(omega)
        || translationSpeed > Constants.Vision.RELOCALIZACAO_VELOCIDADE_MAX_MPS
        || Math.max(yawRate, omega) > Constants.Vision.RELOCALIZACAO_OMEGA_MAX_RAD_S) {
      stationarySince = Double.NaN;
      consensus.reset();
      relocalizationStatus = "WaitingForStationaryRobotAndNeutralSticks";
      return false;
    }
    if (!Double.isFinite(stationarySince)) stationarySince = now;
    if (now - stationarySince < Constants.Vision.RELOCALIZACAO_TEMPO_PARADO_S) {
      relocalizationStatus = "WaitingForStationaryRobotAndNeutralSticks";
      return false;
    }
    // MT1 is independent of the old heading; MT2 cannot establish an unknown field yaw.
    Pose2d pose = inputs.poseMegaTag1;
    double timestamp = inputs.timestampMegaTag1;
    int tags = inputs.quantidadeTagsMegaTag1;
    double distance = inputs.distanciaMediaTagsMegaTag1;
    double ambiguity = inputs.ambiguidadeMinimaMegaTag1;
    String reason = cameraRejection(pose, timestamp, tags, distance);
    if (reason.equals("NoPoseTags") && !inputs.statusMegaTag1.equals("NotReported"))
      reason = inputs.statusMegaTag1;
    // Incomplete metadata is permitted only for a close, translation-only reset,
    // with a known visible primary tag. A full yaw reset still needs validated fiducials.
    if (reason.equals("None") && inputs.fiduciaisMegaTag1Disponiveis && !inputs.idsValidosMegaTag1)
      reason = "UnknownFiducial";
    boolean headingTrusted = inputs.idsValidosMegaTag1 && (tags >= 2
        || (distance <= Constants.Vision.DISTANCIA_MAXIMA_TAG_UNICA_HEADING_METROS
            && knownGoodAmbiguity(ambiguity, Constants.Vision.RELOCALIZACAO_AMBIGUIDADE_MAX)));
    if (reason.equals("None") && !inputs.idsValidosMegaTag1
        && (!isDirectDistance(distance) || !inputs.temAlvo
            || fieldLayout.getTagPose(inputs.aprilTagID).isEmpty()))
      reason = "NoKnownPoseFiducials";
    if (reason.equals("None") && (timestamp <= Math.max(relocalizationRequestedAt, stationarySince)
        || timestamp > now || now - timestamp > Constants.Vision.RELOCALIZACAO_IDADE_MAXIMA_S))
      reason = "WaitingForFreshFrame";
    if (reason.equals("None") && (distance > Constants.Vision.RELOCALIZACAO_DISTANCIA_MAX_M
        || (!headingTrusted && !isDirectDistance(distance)))) reason = "TagTooFarForReset";
    if (reason.equals("None") && tags == 1 && !translationAmbiguityAllowed(ambiguity))
      reason = "SingleTagAmbiguity";
    if (!reason.equals("None")) {
      consensus.reset();
      relocalizationStatus = reason;
      return false;
    }
    if (timestamp <= lastRelocalizationTimestamp) return false;
    lastRelocalizationTimestamp = timestamp;
    if (consensus.count() > 0 && consensusIncludesHeading != headingTrusted) consensus.reset();
    consensusIncludesHeading = headingTrusted;
    // In translation-only mode keep the existing field heading, not a noisy MT1 yaw.
    Pose2d resetPose = headingTrusted ? pose : new Pose2d(pose.getTranslation(), drive.getHeading());
    if (!consensus.add(resetPose, timestamp)) {
      relocalizationStatus = "ConfirmingConsistentFrames";
      return false;
    }
    // Explicit reset can work even on the bench without odometry history. Normal fusion cannot.
    drive.relocalizeFromVision(resetPose);
    ultimoTimestampAceito = now; // prevent fusing captures made before the reset
    lastRelocalizationReset = now;
    if (headingTrusted) { lastYawFusionTimestamp = timestamp; yawFusionCount++; }
    SmartDashboard.putBoolean("VisionTuning/YawFused", headingTrusted);
    relocalizationPending = false;
    relocalizationStatus = headingTrusted ? "Success" : "SuccessTranslationOnly";
    return true;
  }

  // ---------------------------------------------------------------------------
  // Game Piece Tracking
  // ---------------------------------------------------------------------------

  /** Fresh visible tag; angular assist only, no translation or scoring pose. */
  public boolean hasFreshAprilTag() {
    return !trackingGamepiece && inputs.pipelineAtual == PIPELINE_APRILTAG && inputs.temAlvo
        && fieldLayout.getTagPose(inputs.aprilTagID).isPresent() && Double.isFinite(inputs.tx);
  }

  /** Returns the primary horizontal target offset, in degrees. */
  public double getTx() {
    return inputs.tx;
  }

  public double getGamepieceArea() {
    return inputs.areaGamepiece;
  }

  /** Returns all Neural Detector detections from the latest Game Piece frame. */
  public LimelightHelpers.RawDetection[] getGamepieceDetections() {
    if (!hasTarget()) {
      return new LimelightHelpers.RawDetection[0];
    }
    return parseRawDetections(inputs.rawDetectionsGamepiece);
  }

  static LimelightHelpers.RawDetection[] parseRawDetections(double[] rawDetectionArray) {
    final int valsPerEntry = 12;
    if (rawDetectionArray == null
        || rawDetectionArray.length == 0
        || rawDetectionArray.length % valsPerEntry != 0) {
      return new LimelightHelpers.RawDetection[0];
    }
    int numDetections = rawDetectionArray.length / valsPerEntry;
    LimelightHelpers.RawDetection[] detections = new LimelightHelpers.RawDetection[numDetections];
    for (int i = 0; i < numDetections; i++) {
      int base = i * valsPerEntry;
      detections[i] =
          new LimelightHelpers.RawDetection(
              (int) rawDetectionArray[base],
              rawDetectionArray[base + 1],
              rawDetectionArray[base + 2],
              rawDetectionArray[base + 3],
              rawDetectionArray[base + 4],
              rawDetectionArray[base + 5],
              rawDetectionArray[base + 6],
              rawDetectionArray[base + 7],
              rawDetectionArray[base + 8],
              rawDetectionArray[base + 9],
              rawDetectionArray[base + 10],
              rawDetectionArray[base + 11]);
    }
    return detections;
  }

  /** Returns whether a valid Game Piece target is detected. */
  public boolean hasTarget() {
    return trackingGamepiece
        && inputs.pipelineAtual == PIPELINE_GAMEPIECE
        && inputs.temAlvoGamepiece;
  }

  /** Enables Game Piece detection. */
  public void enableGamepieceTracking() {
    if (relocalizationPending) cancelRelocalization("CancelledGamepieceTracking");
    trackingGamepiece = true;
    inputs.temAlvoGamepiece = false;
    inputs.rawDetectionsGamepiece = new double[0];
    io.definirPipeline(PIPELINE_GAMEPIECE);
  }

  /** Restores AprilTag detection. */
  public void disableGamepieceTracking() {
    trackingGamepiece = false;
    io.definirPipeline(PIPELINE_APRILTAG);
  }
}
