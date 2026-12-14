package frc.robot.sharks;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * Robot-wide constants.
 *
 * <p>This class should not be used for any logic; it only holds numeric, boolean and string values
 * grouped by subsystem. Hardware calibration values (encoder offsets, sensor mounting) live in
 * {@link OffsetsConstants}.
 */
public final class Constants {

  /**
   * Mode used when the code is not running on a real roboRIO. Change to {@code REPLAY} to replay
   * logs.
   */
  public static final Mode MODO_SIMULACAO = Mode.SIM;

  /** Current runtime mode: {@code REAL} on a roboRIO, otherwise {@link #MODO_SIMULACAO}. */
  public static final Mode MODO_ATUAL = RobotBase.isReal() ? Mode.REAL : MODO_SIMULACAO;

  /** true: rearme manual BACK; false: rearme automatico seguro em teleop.
   * Intertravamentos de falhas presentes e do Driver Station permanecem ativos.
   */
  public static final boolean SEGURANCA_ATIVA = true;

  /** Robot runtime modes. */
  public enum Mode {
    /** Running on a real robot. */
    REAL,
    /** Running a physics simulation. */
    SIM,
    /** Replaying a log file. */
    REPLAY
  }

  /** Driver Station controller ports. */
  public static final class Controles {
    public static final int PORTA_DRIVER = 0;
    public static final int PORTA_OPERADOR = 1;

    private Controles() {}
  }

  /** Power / brownout parameters. */
  public static final class Energia {
    /** Battery voltage below which the roboRIO enters brownout (default is 6.75 V on roboRIO 2). */
    public static final double TENSAO_BROWNOUT_VOLTS = 6.3;

    private Energia() {}
  }

  /** Swerve: parametros fisicos, limites de controle e configuracoes CAN/motores. */
  public static final class Swerve {

    /** Robot mass including battery and bumpers, in kilograms. */
    public static final double MASSA_COM_BATERIA_E_BUMPERS_KG = 20.4;

    /** Distance between the centers of adjacent wheels, in meters (21 in). */
    public static final double DISTANCIA_ENTRE_RODAS_METROS = Units.inchesToMeters(21.0);

    /** Half of {@link #DISTANCIA_ENTRE_RODAS_METROS}; each module's offset from the center. */
    public static final double MEIA_DISTANCIA_ENTRE_RODAS_METROS =
        DISTANCIA_ENTRE_RODAS_METROS / 2.0;

    /** Estimated robot moment of inertia about the vertical axis, in kg*m^2. */
    public static final double MOMENTO_INERCIA_ESTIMADO_KG_M2 = 2.491;

    /** Drive motor stator current limit, in amps. */
    public static final double LIMITE_CORRENTE_TRACAO_AMPERES = 60.0;

    /** Steer motor stator current limit, in amps. */
    public static final double LIMITE_CORRENTE_DIRECAO_AMPERES = 40.0;
    // Limites de alimentacao (distintos dos limites de estator).
    // Valores iniciais conservadores; validar no robo real.
    public static final double LIMITE_ALIMENTACAO_TRACAO_A = 35.0;
    public static final double LIMITE_ALIMENTACAO_DIRECAO_A = 20.0;
    // Ativar somente apos medir o sinal e a magnitude do acoplamento em cada modulo.
    public static final boolean COMPENSAR_ACOPLAMENTO = true;

    // =======================================================================
    // SHARKS | AJUSTES PRINCIPAIS DE VELOCIDADE
    // Edite SOMENTE este bloco para ajustar os dois modos de conducao.
    // Unidades: m/s, m/s^2, rad/s e rad/s^2. Valores iniciais CONSERVADORES,
    // que ainda precisam ser medidos e validados em campo com o robo real.
    // =======================================================================

    /** Modo lento: velocidade linear maxima do centro do robo (m/s). */
    public static final double VELOCIDADE_MAXIMA_MPS_LENTO = 2.10;

    /** Modo lento: aceleracao linear maxima solicitada (m/s^2). */
    public static final double ACELERACAO_MAXIMA_MPS2_LENTO = 2.65;

    /** Modo rapido: velocidade linear maxima do centro do robo (m/s). */
    public static final double VELOCIDADE_MAXIMA_MPS_RAPIDO = 4.20;

    /** Modo rapido: aceleracao linear maxima solicitada (m/s^2). */
    public static final double ACELERACAO_MAXIMA_MPS2_RAPIDO = 5.30;

    /** Modo lento: velocidade angular maxima (rad/s). */
    public static final double VELOCIDADE_ANGULAR_MAXIMA_RAD_S_LENTO =
        Units.degreesToRadians(240.0);

    /** Modo rapido: velocidade angular maxima (rad/s). */
    public static final double VELOCIDADE_ANGULAR_MAXIMA_RAD_S_RAPIDO =
        Units.degreesToRadians(600.0);

    /** Aceleracao angular limitada no comando do piloto (rad/s^2). */
    public static final double ACELERACAO_ANGULAR_MAXIMA_RAD_S2 =
        Units.degreesToRadians(360.0);

    /** Limite operacional estimado: MK4i L2, Kraken X60, raio 48.2 mm. Validar em campo. */
    public static final double VELOCIDADE_MAXIMA_FISICA_ESTIMADA_MPS = 4.20;

    /** Valor global de referencia para diagnosticos e configuracoes legadas. */
    public static final double VELOCIDADE_MAXIMA_MPS =
        Math.min(VELOCIDADE_MAXIMA_MPS_RAPIDO, VELOCIDADE_MAXIMA_FISICA_ESTIMADA_MPS);

    /** Maior aceleracao de translacao configurada para teleop. */
    public static final double ACELERACAO_MAXIMA_MPS2 =
        Math.max(ACELERACAO_MAXIMA_MPS2_LENTO, ACELERACAO_MAXIMA_MPS2_RAPIDO);

    /** Maior velocidade angular configurada para o comando de movimento. */
    public static final double VELOCIDADE_ANGULAR_MAXIMA_RAD_S =
        VELOCIDADE_ANGULAR_MAXIMA_RAD_S_RAPIDO;

    /** Joystick deadband applied to the rotation axis. */
    public static final double DEADBAND_JOYSTICK = 0.03;

    /** Robot control loop period, in seconds. */
    public static final double PERIODO_CONTROLE_SEGUNDOS = 0.02;

    private static final Slot0Configs GANHOS_DIRECAO =
        new Slot0Configs()
            .withKP(25.0)
            .withKI(0.0)
            .withKD(2.5)
            .withKS(0.0)
            .withKV(0.12)
            .withKA(0.0)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);

    private static final Slot0Configs GANHOS_TRACAO =

        // SensorToMechanismRatio = 6.75: a unidade de velocidade e rotacao da roda/s.
        // Estimativa inicial (0.12 * 6.75); validar e substituir pelo resultado do SysId.
        new Slot0Configs().withKP(0.2).withKI(0.0).withKD(0.08).withKS(0.24).withKV(0.81).withKA(0.0);

    private static final ClosedLoopOutputType SAIDA_DIRECAO = ClosedLoopOutputType.Voltage;

    private static final ClosedLoopOutputType SAIDA_TRACAO = ClosedLoopOutputType.Voltage;

    private static final DriveMotorArrangement MOTOR_TRACAO =
        DriveMotorArrangement.TalonFX_Integrated;

    private static final SteerMotorArrangement MOTOR_DIRECAO =
        SteerMotorArrangement.TalonFX_Integrated;

    private static final SteerFeedbackType SENSOR_DIRECAO = SteerFeedbackType.FusedCANcoder;

    /** Stator current at which the wheel is assumed to slip. */
    private static final Current CORRENTE_DE_ESCORREGAMENTO =
        Amps.of(LIMITE_CORRENTE_TRACAO_AMPERES);

    private static final TalonFXConfiguration CONFIGURACAO_TRACAO = new TalonFXConfiguration();

    private static final TalonFXConfiguration CONFIGURACAO_DIRECAO =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(Amps.of(LIMITE_CORRENTE_DIRECAO_AMPERES))
                    .withStatorCurrentLimitEnable(true));

    private static final CANcoderConfiguration CONFIGURACAO_ENCODER = new CANcoderConfiguration();

    /** Pigeon 2 configuration, including its mounting orientation. */
    public static final Pigeon2Configuration CONFIGURACAO_PIGEON =
        new Pigeon2Configuration()
            .withMountPose(
                new MountPoseConfigs()
                    .withMountPoseYaw(OffsetsConstants.Pigeon.YAW)
                    .withMountPosePitch(OffsetsConstants.Pigeon.PITCH)
                    .withMountPoseRoll(OffsetsConstants.Pigeon.ROLL));

    /** Estimated usable drivetrain speed at 12 V; not a measured free speed. */
    public static final LinearVelocity VELOCIDADE_FISICA_A_12V = MetersPerSecond.of(VELOCIDADE_MAXIMA_FISICA_ESTIMADA_MPS);

    /** Nominal rotor rotations per module azimuth rotation; validate sign and magnitude. */
    private static final double RELACAO_ACOPLAMENTO = 25.0 / 7.0;

    /** Drive motor to wheel gear reduction. */
    private static final double REDUCAO_TRACAO = 6.75;

    /** Steer motor to module gear reduction. */
    private static final double REDUCAO_DIRECAO = 150.0 / 7.0;

    /**
     * Wheel radius, computed from a 0.0964 m diameter.
     *
     * <p>NOTE: the original inline comment stated "96.8 mm = 48.4 mm", which does not match this
     * value. Verify the real wheel diameter.
     */
    private static final Distance RAIO_RODA = Meters.of(0.0508);

    private static final boolean INVERTER_LADO_ESQUERDO_ANTIGO = true;
    private static final boolean INVERTER_LADO_DIREITO_ANTIGO = false;

    /** CAN ID of the Pigeon 2. */
    private static final int ID_PIGEON = 22;

    private static final MomentOfInertia INERCIA_DIRECAO = KilogramSquareMeters.of(0.004);

    private static final MomentOfInertia INERCIA_TRACAO = KilogramSquareMeters.of(0.020);

    private static final Voltage ATRITO_DIRECAO = Volts.of(0.2);

    private static final Voltage ATRITO_TRACAO = Volts.of(0.25);

    /** Drivetrain-level constants (CAN bus name, Pigeon 2 ID and configuration). */
    public static final SwerveDrivetrainConstants DRIVETRAIN =
        new SwerveDrivetrainConstants()
            .withPigeon2Id(ID_PIGEON)
            .withPigeon2Configs(CONFIGURACAO_PIGEON);

    /** CAN bus the drivetrain devices are connected to. */
    public static final CANBus CAN_BUS = new CANBus(DRIVETRAIN.CANBusName);

    /** Factory that stamps out per-module constants sharing the same mechanical configuration. */
    private static final SwerveModuleConstantsFactory<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        FABRICA_MODULOS =
            new SwerveModuleConstantsFactory<
                    TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
                .withDriveMotorGearRatio(REDUCAO_TRACAO)
                .withSteerMotorGearRatio(REDUCAO_DIRECAO)
                .withCouplingGearRatio(RELACAO_ACOPLAMENTO)
                .withWheelRadius(RAIO_RODA)
                .withSteerMotorGains(GANHOS_DIRECAO)
                .withDriveMotorGains(GANHOS_TRACAO)
                .withSteerMotorClosedLoopOutput(SAIDA_DIRECAO)
                .withDriveMotorClosedLoopOutput(SAIDA_TRACAO)
                .withSlipCurrent(CORRENTE_DE_ESCORREGAMENTO)
                .withSpeedAt12Volts(VELOCIDADE_FISICA_A_12V)
                .withDriveMotorType(MOTOR_TRACAO)
                .withSteerMotorType(MOTOR_DIRECAO)
                .withFeedbackSource(SENSOR_DIRECAO)
                .withDriveMotorInitialConfigs(CONFIGURACAO_TRACAO)
                .withSteerMotorInitialConfigs(CONFIGURACAO_DIRECAO)
                .withEncoderInitialConfigs(CONFIGURACAO_ENCODER)
                .withSteerInertia(INERCIA_DIRECAO)
                .withDriveInertia(INERCIA_TRACAO)
                .withSteerFrictionVoltage(ATRITO_DIRECAO)
                .withDriveFrictionVoltage(ATRITO_TRACAO);

    /** Distance of each module from the robot center along each axis. */
    private static final Distance MEIA_DISTANCIA_MODULOS =
        Meters.of(MEIA_DISTANCIA_ENTRE_RODAS_METROS);

    // Limelight side is +X; the battery side is now +Y (left).
    // Motor inversions stay with the PHYSICAL modules, not their new logical corners.
    /** Front-left module (steer 4, drive 3, encoder 10). */
    public static final SwerveModuleConstants<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        FRONT_LEFT =
            criarModulo(
                4,
                3,
                10,
                OffsetsConstants.Swerve.FRENTE_ESQUERDA,
                MEIA_DISTANCIA_MODULOS,
                MEIA_DISTANCIA_MODULOS,
                INVERTER_LADO_DIREITO_ANTIGO,
                true,
                false);

    /** Front-right module (steer 8, drive 7, encoder 12). */
    public static final SwerveModuleConstants<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        FRONT_RIGHT =
            criarModulo(
                8,
                7,
                12,
                OffsetsConstants.Swerve.FRENTE_DIREITA,
                MEIA_DISTANCIA_MODULOS,
                MEIA_DISTANCIA_MODULOS.unaryMinus(),
                INVERTER_LADO_DIREITO_ANTIGO,
                true,
                false);

    /** Back-left module (steer 2, drive 1, encoder 9). */
    public static final SwerveModuleConstants<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        BACK_LEFT =
            criarModulo(
                2,
                1,
                9,
                OffsetsConstants.Swerve.TRAS_ESQUERDA,
                MEIA_DISTANCIA_MODULOS.unaryMinus(),
                MEIA_DISTANCIA_MODULOS,
                INVERTER_LADO_ESQUERDO_ANTIGO,
                true,
                false);

    /** Back-right module (steer 6, drive 5, encoder 11). */
    public static final SwerveModuleConstants<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        BACK_RIGHT =
            criarModulo(
                6,
                5,
                11,
                OffsetsConstants.Swerve.TRAS_DIREITA,
                MEIA_DISTANCIA_MODULOS.unaryMinus(),
                MEIA_DISTANCIA_MODULOS.unaryMinus(),
                INVERTER_LADO_ESQUERDO_ANTIGO,
                true,
                false);

    /**
     * Creates the constants for a single module from the shared factory.
     *
     * @param idDirecao CAN ID of the steer motor
     * @param idTracao CAN ID of the drive motor
     * @param idEncoder CAN ID of the CANcoder
     * @param offsetEncoder CANcoder magnet offset
     * @param posicaoX module X position relative to the robot center (forward is positive)
     * @param posicaoY module Y position relative to the robot center (left is positive)
     * @param inverterTracao whether the drive motor is inverted
     * @param inverterDirecao whether the steer motor is inverted
     * @param inverterEncoder whether the CANcoder is inverted
     * @return the module constants
     */
    private static SwerveModuleConstants<
            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        criarModulo(
            int idDirecao,
            int idTracao,
            int idEncoder,
            Angle offsetEncoder,
            Distance posicaoX,
            Distance posicaoY,
            boolean inverterTracao,
            boolean inverterDirecao,
            boolean inverterEncoder) {
      return FABRICA_MODULOS.createModuleConstants(
          idDirecao,
          idTracao,
          idEncoder,
          offsetEncoder,
          posicaoX,
          posicaoY,
          inverterTracao,
          inverterDirecao,
          inverterEncoder);
    }

    private Swerve() {}
  }

  /** Joystick shaping parameters for teleoperated driving. */
  public static final class ControlesDrive {
    /** Radial deadband applied to the translation stick. */
    public static final double DEADBAND_RADIAL = 0.07;

    /** Exponent applied to the translation magnitude for finer control at low speeds. */
    public static final double EXPO_TRANSLACAO = 3;

    /** Minimum value of the dominant axis required to engage axis snapping. */
    public static final double EIXO_PRINCIPAL_MINIMO_SNAP = 0.25;

    /** Secondary axis must be below this LOWER value to engage axis snapping. */
    public static final double EIXO_SECUNDARIO_ENTRAR_SNAP = 0.12;

    /** Secondary axis must exceed this HIGHER value to leave snapping (hysteresis). */
    public static final double EIXO_SECUNDARIO_SAIR_SNAP = 0.20;

    private ControlesDrive() {}
  }

  /** Limites iniciais de protecao; validar com o centro de massa real. */
  public static final class Seguranca {
    public static final double WATCHDOG_ODOMETRIA_S = 0.10;
    // Short watchdog failures warn only; an autonomous with no wheel odometry cannot navigate safely.
    public static final double ODOMETRIA_AUTO_PARADA_S = 0.75;
    public static final double ODOMETRIA_TELEOP_FALLBACK_S = 0.25;
    public static final double CAN_TRANSIENT_GRACE_S = 0.15;
    public static final double TEMPO_RECUPERACAO_S = 0.50;
    public static final double INTERVALO_RECONFIGURACAO_S = 0.25;
    public static final double TENSAO_REDUCAO_V = 10.0;
    public static final double TENSAO_PARADA_V = 7.0;
    // Habilitar somente apos calibrar MountPose (PITCH/ROLL) do Pigeon 2 com o robo plano no chao.
    public static final boolean PROTECAO_INCLINACAO_ATIVA = false;
    public static final double INCLINACAO_REDUCAO_GRAUS = 10.0;
    public static final double INCLINACAO_PARADA_GRAUS = 18.0;
    // SysId somente em TEST, com supervisao e area livre; habilitar apos revisao.
    public static final boolean SYSID_HABILITADO = false;
    // Alinhamento apenas angular, sem aproximacao automatica.
    public static final double ALINHAMENTO_KP = 0.05;
    public static final double ALINHAMENTO_MAX_RAD_S = 0.8;
    private Seguranca() {}
  }

  /** Heading-hold controller parameters. */
  public static final class Heading {
    public static final double KP = 30.0;
    public static final double KI = 0.0;
    public static final double KD = 10.0;

    /** Maximum rotational speed commanded by the heading correction, in rad/s. */
    public static final double VELOCIDADE_CORRECAO_MAXIMA_RAD_S = Units.degreesToRadians(120.0);

    /** Maximum rotational acceleration commanded by the heading correction, in rad/s^2. */
    public static final double ACELERACAO_CORRECAO_MAXIMA_RAD_S2 = Units.degreesToRadians(540.0);

    /** Position error below which the heading is considered reached, in radians. */
    public static final double TOLERANCIA_POSICAO_RAD = Units.degreesToRadians(0.5);

    /** Velocity below which the heading is considered settled, in rad/s. */
    public static final double TOLERANCIA_VELOCIDADE_RAD_S = Units.degreesToRadians(2.0);

    private Heading() {}
  }

  /** PathPlanner path-following parameters. */
  public static final class Autonomo {
    /** Additional autonomous voltage FF; initial physical estimate, validate in SIM/REAL. */
    public static final boolean FF_AUTONOMO_HABILITADO = true;
    /** Use a measured kA (V per m/s²) only after validation. Zero uses projected motor-force model. */
    public static final double FF_KA_VOLTS_POR_MPS2 = 0.001;
    /** Suppress planned FF when safety/ramp limits substantially change the request. */
    public static final double FF_MAX_DIVERGENCIA_LINEAR_MPS = 0.02;
    public static final double FF_MAX_DIVERGENCIA_ANGULAR_RAD_S = 0.5;
    /** Maximum allowed additive drive voltage from PathPlanner feedforward. */
    public static final double FF_VOLTS_MAX = 3.0;
    /** Proportional gain for translation tracking. */
    public static final double KP_TRANSLACAO = 9.5;

    /** Proportional gain for rotation tracking. */
    public static final double KP_ROTACAO = 7.0;

    /** Initial estimated wheel/carpet coefficient; keep synchronized with PathPlanner settings. */
    public static final double COEFICIENTE_ATRITO_RODA = 1.1;

    // Limites independentes do modo lento/rapido do piloto. O perfil do PathPlanner
    // e mais conservador (2 m/s, 2 m/s^2); a margem permite corrigir erro de seguimento.
    public static final double MAX_VELOCIDADE_MPS = 3.0;
    public static final double MAX_ACELERACAO_MPS2 = 4.0;
    public static final double MAX_OMEGA_RAD_S = Math.toRadians(180.0);
    public static final double MAX_ALPHA_RAD_S2 = Math.toRadians(360.0);

    public static final double CORRECAO_KP_TRANSLACAO = 2.5;
    public static final double CORRECAO_KP_ROTACAO = 4.0;
    public static final double CORRECAO_MAX_MPS = 0.75;
    public static final double CORRECAO_MAX_OMEGA_RAD_S = Math.toRadians(90.0);
    public static final double CORRECAO_TOLERANCIA_M = 0.001;
    public static final double CORRECAO_TOLERANCIA_RAD = Math.toRadians(1.5);
    public static final double CORRECAO_TOLERANCIA_MPS = 0.01;
    public static final double CORRECAO_TOLERANCIA_OMEGA_RAD_S = Math.toRadians(4.0);
    public static final int CORRECAO_CICLOS_ESTAVEIS = 25;
    public static final double CORRECAO_TIMEOUT_S = 3;

    private Autonomo() {}
  }

  /** Limelight / AprilTag vision parameters. */
  public static final class Vision {
    // A area ta da Limelight e uma proxy de proximidade, nao distancia em metros.
    // Valor inicial (~0.5 m); medir ta com a peca a 0.5 m para ajuste fino.
    public static final boolean APROXIMACAO_GAMEPIECE_HABILITADA = true;
    public static final double AREA_PARADA_GAMEPIECE_PERCENT = 10.0;
    public static final double IDADE_MAXIMA_GAMEPIECE_S = 0.50;
    public static final edu.wpi.first.apriltag.AprilTagFields CAMPO =
        edu.wpi.first.apriltag.AprilTagFields.k2026RebuiltAndymark; //Preciso alterar quando lançar a temporada.
    /** NetworkTables name of the Limelight camera. */
    public static final String NOME_LIMELIGHT = "limelight";

    /** Measurements from tags farther than this are rejected, in meters. */
    public static final double DISTANCIA_MAXIMA_VISAO_METROS = 6.0;

    // Faixa de fusão direta inspirada na Maximus: não depende da pose anterior.
    public static final double DISTANCIA_FUSAO_DIRETA_M = 3.0;
    public static final double AMBIGUIDADE_MAXIMA_TRANSLACAO = 0.70;
    public static final double FUSAO_DIRETA_XY_MULTIPLAS_TAGS_M = 0.08;
    public static final double FUSAO_DIRETA_XY_TAG_UNICA_M = 0.20;

    /** Measurements are rejected while the robot rotates faster than this, in rad/s. */
    public static final double VELOCIDADE_ANGULAR_MAXIMA_PARA_VISAO_RAD_S =
        Units.degreesToRadians(540.0);

    /** Maximum distance at which a single tag may be used for heading, in meters. */
    public static final double DISTANCIA_MAXIMA_TAG_UNICA_HEADING_METROS = 2.5;

    /** Maximum pose ambiguity at which a single tag may be used for heading. */
    public static final double AMBIGUIDADE_MAXIMA_TAG_UNICA_HEADING = 0.15;

    // Relocalização manual (LB): somente com robô parado e frames MT1 consistentes.
    public static final double RELOCALIZACAO_TIMEOUT_S = 8.0;
    public static final double RELOCALIZACAO_IDADE_MAXIMA_S = 0.25;
    public static final double RELOCALIZACAO_VELOCIDADE_MAX_MPS = 0.15;
    public static final double RELOCALIZACAO_OMEGA_MAX_RAD_S = Units.degreesToRadians(15.0);
    public static final double RELOCALIZACAO_AMBIGUIDADE_MAX = 0.25;
    public static final double RELOCALIZACAO_DISTANCIA_MAX_M = 4.0;
    public static final int RELOCALIZACAO_FRAMES = 3;
    public static final double RELOCALIZACAO_CONSISTENCIA_XY_M = 0.25;
    public static final double RELOCALIZACAO_CONSISTENCIA_HEADING_RAD = Units.degreesToRadians(12.0);
    public static final double RELOCALIZACAO_TEMPO_PARADO_S = 0.30;

    public static final double MT1_DESVIO_XY_MULTIPLAS_TAGS_METROS = 0.45;
    public static final double MT1_DESVIO_XY_TAG_UNICA_METROS = 0.80;
    public static final double MT1_DESVIO_THETA_MULTIPLAS_TAGS_RAD = Units.degreesToRadians(4.0);
    public static final double MT1_DESVIO_THETA_TAG_UNICA_RAD = Units.degreesToRadians(10.0);

    public static final double MT2_DESVIO_XY_MULTIPLAS_TAGS_METROS = 0.30;
    public static final double MT2_DESVIO_XY_TAG_UNICA_METROS = 0.70;

    /** Effectively infinite theta deviation: MegaTag 2 must never correct heading. */
    public static final double MT2_DESVIO_THETA_RAD = 1_000_000.0;

    private Vision() {}
  }

  private Constants() {}
}
