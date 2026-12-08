package frc.robot.sharks.subsystems.swerve.control;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.sharks.Constants;

/**
 * Exposes autonomous path-following and endpoint-correction tuning parameters to NetworkTables
 * (Elastic) so gains can be tuned live without redeploying robot code.
 */
public final class AutoTuning {
  public static final String DASHBOARD = "AutoTuning/";

  private AutoTuning() {}

  /** Sanitized snapshot of live autonomous tuning parameters. */
  public record Settings(
      double translationKP,
      double translationKI,
      double translationKD,
      double rotationKP,
      double rotationKI,
      double rotationKD,
      double correcaoTranslationKP,
      double correcaoRotationKP,
      double correcaoMaxMps,
      double correcaoMaxOmegaRadS,
      double correcaoToleranciaM,
      double correcaoToleranciaRad,
      double correcaoTimeoutS,
      boolean ffHabilitado,
      double ffKaVoltsPerMps2,
      boolean usarVisaoNoAuto) {

    public PoseCorrectionController.Config toCorrecaoConfig() {
      return new PoseCorrectionController.Config(
          correcaoTranslationKP,
          correcaoRotationKP,
          correcaoMaxMps,
          correcaoMaxOmegaRadS,
          correcaoToleranciaM,
          correcaoToleranciaRad);
    }
  }

  /** Returns the compiled defaults from {@link Constants.Autonomo}. */
  public static Settings defaults() {
    return new Settings(
        Constants.Autonomo.KP_TRANSLACAO,
        0.0,
        0.0,
        Constants.Autonomo.KP_ROTACAO,
        0.0,
        0.0,
        Constants.Autonomo.CORRECAO_KP_TRANSLACAO,
        Constants.Autonomo.CORRECAO_KP_ROTACAO,
        Constants.Autonomo.CORRECAO_MAX_MPS,
        Constants.Autonomo.CORRECAO_MAX_OMEGA_RAD_S,
        Constants.Autonomo.CORRECAO_TOLERANCIA_M,
        Constants.Autonomo.CORRECAO_TOLERANCIA_RAD,
        Constants.Autonomo.CORRECAO_TIMEOUT_S,
        Constants.Autonomo.FF_AUTONOMO_HABILITADO,
        Constants.Autonomo.FF_KA_VOLTS_POR_MPS2,
        true);
  }

  /** Clamps and validates raw dashboard numbers, falling back to {@code Constants.Autonomo}. */
  public static Settings sanitize(
      double translationKP,
      double translationKI,
      double translationKD,
      double rotationKP,
      double rotationKI,
      double rotationKD,
      double correcaoTranslationKP,
      double correcaoRotationKP,
      double correcaoMaxMps,
      double correcaoMaxOmegaDegPerSec,
      double correcaoToleranciaM,
      double correcaoToleranciaDeg,
      double correcaoTimeoutS,
      boolean ffHabilitado,
      double ffKaVoltsPerMps2,
      boolean usarVisaoNoAuto) {
    Settings def = defaults();
    return new Settings(
        clampOrDefault(translationKP, 0.0, 30.0, def.translationKP()),
        clampOrDefault(translationKI, 0.0, 5.0, def.translationKI()),
        clampOrDefault(translationKD, 0.0, 5.0, def.translationKD()),
        clampOrDefault(rotationKP, 0.0, 30.0, def.rotationKP()),
        clampOrDefault(rotationKI, 0.0, 5.0, def.rotationKI()),
        clampOrDefault(rotationKD, 0.0, 5.0, def.rotationKD()),
        clampOrDefault(correcaoTranslationKP, 0.0, 15.0, def.correcaoTranslationKP()),
        clampOrDefault(correcaoRotationKP, 0.0, 15.0, def.correcaoRotationKP()),
        clampOrDefault(correcaoMaxMps, 0.05, 3.0, def.correcaoMaxMps()),
        Math.toRadians(
            clampOrDefault(
                correcaoMaxOmegaDegPerSec,
                5.0,
                360.0,
                Math.toDegrees(def.correcaoMaxOmegaRadS()))),
        clampOrDefault(correcaoToleranciaM, 0.001, 0.25, def.correcaoToleranciaM()),
        Math.toRadians(
            clampOrDefault(
                correcaoToleranciaDeg, 0.1, 15.0, Math.toDegrees(def.correcaoToleranciaRad()))),
        clampOrDefault(correcaoTimeoutS, 0.2, 10.0, def.correcaoTimeoutS()),
        ffHabilitado,
        clampOrDefault(ffKaVoltsPerMps2, 0.0, 2.0, def.ffKaVoltsPerMps2()),
        usarVisaoNoAuto);
  }

  private static double clampOrDefault(double value, double min, double max, double fallback) {
    return Double.isFinite(value) ? MathUtil.clamp(value, min, max) : fallback;
  }

  /** Publishes default tuning keys to SmartDashboard if they do not exist yet. */
  public static void publicarDefaults() {
    Settings def = defaults();
    SmartDashboard.setDefaultNumber(DASHBOARD + "TranslationKP", def.translationKP());
    SmartDashboard.setDefaultNumber(DASHBOARD + "TranslationKI", def.translationKI());
    SmartDashboard.setDefaultNumber(DASHBOARD + "TranslationKD", def.translationKD());
    SmartDashboard.setDefaultNumber(DASHBOARD + "RotationKP", def.rotationKP());
    SmartDashboard.setDefaultNumber(DASHBOARD + "RotationKI", def.rotationKI());
    SmartDashboard.setDefaultNumber(DASHBOARD + "RotationKD", def.rotationKD());

    SmartDashboard.setDefaultNumber(
        DASHBOARD + "CorrecaoTranslationKP", def.correcaoTranslationKP());
    SmartDashboard.setDefaultNumber(DASHBOARD + "CorrecaoRotationKP", def.correcaoRotationKP());
    SmartDashboard.setDefaultNumber(DASHBOARD + "CorrecaoMaxMps", def.correcaoMaxMps());
    SmartDashboard.setDefaultNumber(
        DASHBOARD + "CorrecaoMaxOmegaDegPerSec", Math.toDegrees(def.correcaoMaxOmegaRadS()));
    SmartDashboard.setDefaultNumber(DASHBOARD + "CorrecaoToleranciaM", def.correcaoToleranciaM());
    SmartDashboard.setDefaultNumber(
        DASHBOARD + "CorrecaoToleranciaDeg", Math.toDegrees(def.correcaoToleranciaRad()));
    SmartDashboard.setDefaultNumber(DASHBOARD + "CorrecaoTimeoutS", def.correcaoTimeoutS());

    SmartDashboard.setDefaultBoolean(DASHBOARD + "FFHabilitado", def.ffHabilitado());
    SmartDashboard.setDefaultNumber(DASHBOARD + "FFKaVoltsPerMps2", def.ffKaVoltsPerMps2());
    SmartDashboard.setDefaultBoolean(DASHBOARD + "UsarVisaoNoAuto", def.usarVisaoNoAuto());

    SmartDashboard.setDefaultNumber(DASHBOARD + "ErroPosicaoM", 0.0);
    SmartDashboard.setDefaultNumber(DASHBOARD + "ErroHeadingDeg", 0.0);
    publicarAplicados(def);
  }

  /** Reads the current tuning entries from SmartDashboard, validates them and updates readbacks. */
  public static Settings lerDoDashboard() {
    Settings def = defaults();
    Settings current =
        sanitize(
            SmartDashboard.getNumber(DASHBOARD + "TranslationKP", def.translationKP()),
            SmartDashboard.getNumber(DASHBOARD + "TranslationKI", def.translationKI()),
            SmartDashboard.getNumber(DASHBOARD + "TranslationKD", def.translationKD()),
            SmartDashboard.getNumber(DASHBOARD + "RotationKP", def.rotationKP()),
            SmartDashboard.getNumber(DASHBOARD + "RotationKI", def.rotationKI()),
            SmartDashboard.getNumber(DASHBOARD + "RotationKD", def.rotationKD()),
            SmartDashboard.getNumber(
                DASHBOARD + "CorrecaoTranslationKP", def.correcaoTranslationKP()),
            SmartDashboard.getNumber(DASHBOARD + "CorrecaoRotationKP", def.correcaoRotationKP()),
            SmartDashboard.getNumber(DASHBOARD + "CorrecaoMaxMps", def.correcaoMaxMps()),
            SmartDashboard.getNumber(
                DASHBOARD + "CorrecaoMaxOmegaDegPerSec",
                Math.toDegrees(def.correcaoMaxOmegaRadS())),
            SmartDashboard.getNumber(DASHBOARD + "CorrecaoToleranciaM", def.correcaoToleranciaM()),
            SmartDashboard.getNumber(
                DASHBOARD + "CorrecaoToleranciaDeg", Math.toDegrees(def.correcaoToleranciaRad())),
            SmartDashboard.getNumber(DASHBOARD + "CorrecaoTimeoutS", def.correcaoTimeoutS()),
            SmartDashboard.getBoolean(DASHBOARD + "FFHabilitado", def.ffHabilitado()),
            SmartDashboard.getNumber(DASHBOARD + "FFKaVoltsPerMps2", def.ffKaVoltsPerMps2()),
            SmartDashboard.getBoolean(DASHBOARD + "UsarVisaoNoAuto", def.usarVisaoNoAuto()));
    publicarAplicados(current);
    return current;
  }

  /** Returns whether vision fusion should run during autonomous mode. */
  public static boolean usarVisaoNoAuto() {
    return SmartDashboard.getBoolean(DASHBOARD + "UsarVisaoNoAuto", true);
  }

  private static void publicarAplicados(Settings settings) {
    SmartDashboard.putNumber(DASHBOARD + "AppliedTranslationKP", settings.translationKP());
    SmartDashboard.putNumber(DASHBOARD + "AppliedTranslationKI", settings.translationKI());
    SmartDashboard.putNumber(DASHBOARD + "AppliedTranslationKD", settings.translationKD());
    SmartDashboard.putNumber(DASHBOARD + "AppliedRotationKP", settings.rotationKP());
    SmartDashboard.putNumber(DASHBOARD + "AppliedRotationKI", settings.rotationKI());
    SmartDashboard.putNumber(DASHBOARD + "AppliedRotationKD", settings.rotationKD());
    SmartDashboard.putNumber(
        DASHBOARD + "AppliedCorrecaoTranslationKP", settings.correcaoTranslationKP());
    SmartDashboard.putNumber(
        DASHBOARD + "AppliedCorrecaoRotationKP", settings.correcaoRotationKP());
    SmartDashboard.putNumber(
        DASHBOARD + "AppliedCorrecaoToleranciaM", settings.correcaoToleranciaM());
    SmartDashboard.putNumber(
        DASHBOARD + "AppliedCorrecaoToleranciaDeg",
        Math.toDegrees(settings.correcaoToleranciaRad()));
    SmartDashboard.putNumber(DASHBOARD + "AppliedCorrecaoTimeoutS", settings.correcaoTimeoutS());
    SmartDashboard.putBoolean(DASHBOARD + "AppliedFFHabilitado", settings.ffHabilitado());
    SmartDashboard.putNumber(DASHBOARD + "AppliedFFKaVoltsPerMps2", settings.ffKaVoltsPerMps2());
    SmartDashboard.putBoolean(DASHBOARD + "AppliedUsarVisaoNoAuto", settings.usarVisaoNoAuto());
  }
}
