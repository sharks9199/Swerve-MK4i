package frc.robot.sharks.subsystems.swerve.module;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.sharks.Constants;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.subsystems.swerve.SwerveOdometry;

import static frc.robot.sharks.util.PhoenixUtil.*;

import java.util.Queue;

/**
 * {@link ModuleIO} implementation for a Talon FX drive motor, a Talon FX turn motor and a
 * CANcoder. Configured using a set of module constants from Phoenix.
 *
 * <p>Device configuration and other behaviors not exposed by {@code Constants.Swerve} can be
 * customized here.
 */
public class ModuleIOReal implements ModuleIO {
  private final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      constants;

  private boolean driveConfigured;
  private boolean turnConfigured;
  private boolean encoderConfigured;
  private final TalonFXConfiguration driveConfig;
  private final TalonFXConfiguration turnConfig;
  private final CANcoderConfiguration cancoderConfig;
  private double couplingReference = Double.NaN;
  private final TalonFX driveTalon;
  private final TalonFX turnTalon;
  private final CANcoder cancoder;

  private final VoltageOut voltageRequest = new VoltageOut(0);
  private final PositionVoltage positionVoltageRequest = new PositionVoltage(0.0);
  private final VelocityVoltage velocityVoltageRequest = new VelocityVoltage(0.0);

  private final TorqueCurrentFOC torqueCurrentRequest = new TorqueCurrentFOC(0);

  @SuppressWarnings("unused")
  private final PositionTorqueCurrentFOC positionTorqueCurrentRequest =
      new PositionTorqueCurrentFOC(0.0);

  private final VelocityTorqueCurrentFOC velocityTorqueCurrentRequest =
      new VelocityTorqueCurrentFOC(0.0);

  private final Queue<Double> timestampQueue;

  private final StatusSignal<Angle> drivePosition;
  private final Queue<Double> drivePositionQueue;
  private final StatusSignal<AngularVelocity> driveVelocity;
  private final StatusSignal<Voltage> driveAppliedVolts;
  private final StatusSignal<Current> driveCurrent;

  private final StatusSignal<Angle> turnAbsolutePosition;
  private final StatusSignal<Angle> turnPosition;
  private final Queue<Double> turnPositionQueue;
  private final StatusSignal<AngularVelocity> turnVelocity;
  private final StatusSignal<Voltage> turnAppliedVolts;
  private final StatusSignal<Current> turnCurrent;


  /**
   * Creates the IO layer for one module, applying all device configuration.
   *
   * @param constants the module's Phoenix constants (CAN IDs, gains, ratios, inversions)
   */
  public ModuleIOReal(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants) {
    this.constants = constants;
    driveTalon = new TalonFX(constants.DriveMotorId, Constants.Swerve.CAN_BUS);
    turnTalon = new TalonFX(constants.SteerMotorId, Constants.Swerve.CAN_BUS);
    cancoder = new CANcoder(constants.EncoderId, Constants.Swerve.CAN_BUS);

    driveConfig = constants.DriveMotorInitialConfigs;
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    driveConfig.Slot0 = copiarSlot0(constants.DriveMotorGains);
    driveConfig.Feedback.SensorToMechanismRatio = constants.DriveMotorGearRatio;
    driveConfig.TorqueCurrent.PeakForwardTorqueCurrent = constants.SlipCurrent;
    driveConfig.TorqueCurrent.PeakReverseTorqueCurrent = -constants.SlipCurrent;
    driveConfig.CurrentLimits.StatorCurrentLimit = constants.SlipCurrent;
    driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    driveConfig.CurrentLimits.SupplyCurrentLimit = Constants.Swerve.LIMITE_ALIMENTACAO_TRACAO_A;
    driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveConfig.MotorOutput.Inverted =
        constants.DriveMotorInverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    driveConfigured = tryUntilOk("Drive " + constants.DriveMotorId, 5,
        () -> driveTalon.getConfigurator().apply(driveConfig, 0.25))
        && tryUntilOk("Zero drive " + constants.DriveMotorId, 5,
            () -> driveTalon.setPosition(0.0, 0.25));

    turnConfig = constants.SteerMotorInitialConfigs;
    turnConfig.CurrentLimits.SupplyCurrentLimit = Constants.Swerve.LIMITE_ALIMENTACAO_DIRECAO_A;
    turnConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    turnConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    turnConfig.Slot0 = copiarSlot0(constants.SteerMotorGains);
    turnConfig.Feedback.FeedbackRemoteSensorID = constants.EncoderId;
    turnConfig.Feedback.FeedbackSensorSource =
        switch (constants.FeedbackSource) {
          case RemoteCANcoder -> FeedbackSensorSourceValue.RemoteCANcoder;
          case FusedCANcoder -> FeedbackSensorSourceValue.FusedCANcoder;
          case SyncCANcoder -> FeedbackSensorSourceValue.SyncCANcoder;
          default -> throw new RuntimeException(
              "You are using an unsupported swerve configuration, which this template does not support without manual customization. The 2025 release of Phoenix supports some swerve configurations which were not available during 2025 beta testing, preventing any development and support from the AdvantageKit developers.");
        };
    turnConfig.Feedback.RotorToSensorRatio = constants.SteerMotorGearRatio;
    turnConfig.MotionMagic.MotionMagicCruiseVelocity = 100.0 / constants.SteerMotorGearRatio;
    turnConfig.MotionMagic.MotionMagicAcceleration =
        turnConfig.MotionMagic.MotionMagicCruiseVelocity / 0.100;
    turnConfig.MotionMagic.MotionMagicExpo_kV = 0.12 * constants.SteerMotorGearRatio;
    turnConfig.MotionMagic.MotionMagicExpo_kA = 0.1;
    turnConfig.ClosedLoopGeneral.ContinuousWrap = true;
    turnConfig.MotorOutput.Inverted =
        constants.SteerMotorInverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    turnConfigured = tryUntilOk("Steer " + constants.SteerMotorId, 5,
        () -> turnTalon.getConfigurator().apply(turnConfig, 0.25));

    cancoderConfig = constants.EncoderInitialConfigs;
    cancoderConfig.MagnetSensor.MagnetOffset = constants.EncoderOffset;
    cancoderConfig.MagnetSensor.SensorDirection =
        constants.EncoderInverted
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    encoderConfigured = tryUntilOk("CANcoder " + constants.EncoderId, 5,
        () -> cancoder.getConfigurator().apply(cancoderConfig, 0.25));

    timestampQueue = SwerveOdometry.getInstance().makeTimestampQueue();

    drivePosition = driveTalon.getPosition();
    drivePositionQueue = SwerveOdometry.getInstance().registerSignal(driveTalon.getPosition());
    driveVelocity = driveTalon.getVelocity();
    driveAppliedVolts = driveTalon.getMotorVoltage();
    driveCurrent = driveTalon.getStatorCurrent();

    turnAbsolutePosition = cancoder.getAbsolutePosition();
    turnPosition = turnTalon.getPosition();
    turnPositionQueue = SwerveOdometry.getInstance().registerSignal(turnTalon.getPosition());
    turnVelocity = turnTalon.getVelocity();
    turnAppliedVolts = turnTalon.getMotorVoltage();
    turnCurrent = turnTalon.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        Drive.ODOMETRY_FREQUENCY, drivePosition, turnPosition);
    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        driveVelocity,
        driveAppliedVolts,
        driveCurrent,
        turnAbsolutePosition,
        turnVelocity,
        turnAppliedVolts,
        turnCurrent);
    ParentDevice.optimizeBusUtilizationForAll(driveTalon, turnTalon);
  }

  @Override
  public boolean recoverConfiguration() {
    if (!edu.wpi.first.wpilibj.DriverStation.isDisabled()) return false;
    // Uma tentativa por chamada; nunca zerar encoder durante a recuperacao.
    if (!encoderConfigured && turnAbsolutePosition.getStatus().isOK()) {
      encoderConfigured = tryUntilOk("CANcoder " + constants.EncoderId, 1,
          () -> cancoder.getConfigurator().apply(cancoderConfig, 0.05));
      return encoderConfigured;
    }
    if (!turnConfigured && turnPosition.getStatus().isOK()) {
      turnConfigured = tryUntilOk("Steer " + constants.SteerMotorId, 1,
          () -> turnTalon.getConfigurator().apply(turnConfig, 0.05));
      return turnConfigured;
    }
    if (!driveConfigured && drivePosition.getStatus().isOK()) {
      driveConfigured = tryUntilOk("Drive " + constants.DriveMotorId, 1,
          () -> driveTalon.getConfigurator().apply(driveConfig, 0.05));
      return driveConfigured;
    }
    return false;
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {

    var driveStatus =
        BaseStatusSignal.refreshAll(drivePosition, driveVelocity, driveAppliedVolts, driveCurrent);
    var turnStatus =
        BaseStatusSignal.refreshAll(turnPosition, turnVelocity, turnAppliedVolts, turnCurrent);
    var turnEncoderStatus = BaseStatusSignal.refreshAll(turnAbsolutePosition);

    // Estado instantaneo para diagnostico; DriveFaultPolicy filtra falhas breves de comunicacao.
    inputs.driveConnected = driveConfigured && driveStatus.isOK();
    inputs.rawDriveRotations = drivePosition.getValueAsDouble();
    inputs.rawTurnRotations = turnPosition.getValueAsDouble();
    inputs.drivePositionRad = Units.rotationsToRadians(drivePosition.getValueAsDouble());
    inputs.driveVelocityRadPerSec = Units.rotationsToRadians(driveVelocity.getValueAsDouble());
    inputs.driveAppliedVolts = driveAppliedVolts.getValueAsDouble();
    inputs.driveCurrentAmps = driveCurrent.getValueAsDouble();

    inputs.turnConnected = turnConfigured && turnStatus.isOK();
    inputs.turnEncoderConnected = encoderConfigured && turnEncoderStatus.isOK();
    inputs.turnAbsolutePosition = Rotation2d.fromRotations(turnAbsolutePosition.getValueAsDouble());
    inputs.turnPosition = Rotation2d.fromRotations(turnPosition.getValueAsDouble());
    inputs.turnVelocityRadPerSec = Units.rotationsToRadians(turnVelocity.getValueAsDouble());
    inputs.turnAppliedVolts = turnAppliedVolts.getValueAsDouble();
    inputs.turnCurrentAmps = turnCurrent.getValueAsDouble();

    inputs.odometryTimestamps =
        timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    double[] driveSamples = drivePositionQueue.stream().mapToDouble(Double::doubleValue).toArray();
    double[] turnSamples = turnPositionQueue.stream().mapToDouble(Double::doubleValue).toArray();
    int count = Math.min(driveSamples.length, turnSamples.length);
    inputs.odometryDrivePositionsRad = new double[count];
    double ratio = couplingRatio();
    if (ratio != 0.0 && !Double.isFinite(couplingReference)) {
      for (int i = 0; i < count; i++) {
        if (Double.isFinite(driveSamples[i]) && Double.isFinite(turnSamples[i])) {
          couplingReference = turnSamples[i];
          break;
        }
      }
    }
    for (int i = 0; i < count; i++) {
      inputs.odometryDrivePositionsRad[i] = Units.rotationsToRadians(ratio == 0.0
          ? driveSamples[i]
          : driveSamples[i] - ratio * (turnSamples[i] - couplingReference));
    }
    if (ratio != 0.0 && Double.isFinite(couplingReference)) {
      inputs.drivePositionRad -= Units.rotationsToRadians(
          ratio * (turnPosition.getValueAsDouble() - couplingReference));
      inputs.driveVelocityRadPerSec -= ratio * inputs.turnVelocityRadPerSec;
    }
    inputs.odometryTurnPositions =
        turnPositionQueue.stream()
            .map((Double value) -> Rotation2d.fromRotations(value))
            .toArray(Rotation2d[]::new);
    timestampQueue.clear();
    drivePositionQueue.clear();
    turnPositionQueue.clear();
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveTalon.setControl(
        switch (constants.DriveMotorClosedLoopOutput) {
          case Voltage -> voltageRequest.withOutput(output);
          case TorqueCurrentFOC -> torqueCurrentRequest.withOutput(output);
        });
  }

  @Override
  public void setTurnOpenLoop(double output) {
    turnTalon.setControl(
        switch (constants.SteerMotorClosedLoopOutput) {
          case Voltage -> voltageRequest.withOutput(output);
          case TorqueCurrentFOC -> torqueCurrentRequest.withOutput(output);
        });
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    setDriveVelocity(velocityRadPerSec, 0.0);
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec, double feedforwardVolts) {
    double velocityRotPerSec = Units.radiansToRotations(velocityRadPerSec);
    double ratio = couplingRatio();
    if (ratio != 0.0 && turnVelocity.getStatus().isOK()
        && Double.isFinite(turnVelocity.getValueAsDouble())) {
      velocityRotPerSec += ratio * turnVelocity.getValueAsDouble();
    }
    driveTalon.setControl(
        switch (constants.DriveMotorClosedLoopOutput) {
          case Voltage -> velocityVoltageRequest.withVelocity(velocityRotPerSec).withFeedForward(feedforwardVolts);
          case TorqueCurrentFOC -> velocityTorqueCurrentRequest.withVelocity(velocityRotPerSec);
        });
  }

  private double couplingRatio() {
    // Talon FX reports wheel-side rotations because SensorToMechanismRatio is set.
    return Constants.Swerve.COMPENSAR_ACOPLAMENTO
        ? constants.CouplingGearRatio / constants.DriveMotorGearRatio : 0.0;
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    turnTalon.setControl(positionVoltageRequest.withPosition(rotation.getRotations()).withSlot(0));
  }

  /** Copia os ganhos para nao alterar o objeto compartilhado de {@code Constants}. */
  private static Slot0Configs copiarSlot0(Slot0Configs origem) {
    return new Slot0Configs()
        .withKP(origem.kP)
        .withKI(origem.kI)
        .withKD(origem.kD)
        .withKS(origem.kS)
        .withKV(origem.kV)
        .withKA(origem.kA)
        .withKG(origem.kG)
        .withStaticFeedforwardSign(origem.StaticFeedforwardSign)
        .withGravityType(origem.GravityType);
  }

  private static void aplicarGanhos(
      Slot0Configs slot, double kP, double kI, double kD, double kS, double kV, double kA) {
    slot.kP = kP;
    slot.kI = kI;
    slot.kD = kD;
    slot.kS = kS;
    slot.kV = kV;
    slot.kA = kA;
  }

  /** Atualiza o Slot0 de tracao ao vivo (TunablePID). A copia local tambem vale na recuperacao. */
  @Override
  public void setDriveGains(
      double kP, double kI, double kD, double kS, double kV, double kA) {
    aplicarGanhos(driveConfig.Slot0, kP, kI, kD, kS, kV, kA);
    tryUntilOk("Drive gains " + constants.DriveMotorId, 1,
        () -> driveTalon.getConfigurator().apply(driveConfig.Slot0, 0.02));
  }

  /** Atualiza o Slot0 de direcao ao vivo (TunablePID). */
  @Override
  public void setTurnGains(
      double kP, double kI, double kD, double kS, double kV, double kA) {
    aplicarGanhos(turnConfig.Slot0, kP, kI, kD, kS, kV, kA);
    tryUntilOk("Steer gains " + constants.SteerMotorId, 1,
        () -> turnTalon.getConfigurator().apply(turnConfig.Slot0, 0.02));
  }
}
