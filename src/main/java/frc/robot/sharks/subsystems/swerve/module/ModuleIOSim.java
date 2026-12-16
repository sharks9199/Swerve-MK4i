package frc.robot.sharks.subsystems.swerve.module;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.sharks.Constants;

/** {@link ModuleIO} implementation that simulates a module with two DC motor models. */
public class ModuleIOSim implements ModuleIO {

  private static final double DRIVE_KP = 0.05;
  private static final double DRIVE_KD = 0.0;
  private double driveKS = 0.0;
  // O ganho do modelo depende da reducao real de cada modulo (V por rad/s da roda).
  private final double driveKV;
  private static final double TURN_KP = 8.0;
  private static final double TURN_KD = 0.0;
  private static final DCMotor DRIVE_GEARBOX = DCMotor.getKrakenX60Foc(1);
  private static final DCMotor TURN_GEARBOX = DCMotor.getKrakenX60Foc(1);

  private final DCMotorSim driveSim;
  private final DCMotorSim turnSim;
  private final boolean turnInverted;

  private boolean driveClosedLoop = false;
  private boolean turnClosedLoop = false;
  private PIDController driveController = new PIDController(DRIVE_KP, 0, DRIVE_KD);
  private PIDController turnController = new PIDController(TURN_KP, 0, TURN_KD);
  private double driveFFVolts = 0.0;
  private double driveAppliedVolts = 0.0;
  private double turnAppliedVolts = 0.0;

  /**
   * Creates a simulated module.
   *
   * @param constants the module's Phoenix constants (gear ratios, inertias, inversion)
   */
  public ModuleIOSim(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants) {
    driveKV = constants.DriveMotorGearRatio / DRIVE_GEARBOX.KvRadPerSecPerVolt;
    driveSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                DRIVE_GEARBOX, constants.DriveInertia, constants.DriveMotorGearRatio),
            DRIVE_GEARBOX);
    turnSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                TURN_GEARBOX, constants.SteerInertia, constants.SteerMotorGearRatio),
            TURN_GEARBOX);

    this.turnInverted = constants.SteerMotorInverted;

    turnController.enableContinuousInput(-Math.PI, Math.PI);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {

    if (driveClosedLoop) {
      driveAppliedVolts =
          driveFFVolts + driveController.calculate(driveSim.getAngularVelocityRadPerSec());
    } else {
      driveController.reset();
    }
    if (turnClosedLoop) {
      double measuredRad = turnSim.getAngularPositionRad() * (turnInverted ? -1.0 : 1.0);
      turnAppliedVolts = turnController.calculate(measuredRad);
      turnAppliedVolts *= (turnInverted ? -1.0 : 1.0);
    } else {
      turnController.reset();
    }

    driveAppliedVolts = MathUtil.clamp(driveAppliedVolts, -12.0, 12.0);
    turnAppliedVolts = MathUtil.clamp(turnAppliedVolts, -12.0, 12.0);
    driveSim.setInputVoltage(driveAppliedVolts);
    turnSim.setInputVoltage(turnAppliedVolts);
    driveSim.update(Constants.Swerve.PERIODO_CONTROLE_SEGUNDOS);
    turnSim.update(Constants.Swerve.PERIODO_CONTROLE_SEGUNDOS);

    inputs.driveConnected = true;
    inputs.drivePositionRad = driveSim.getAngularPositionRad();
    inputs.driveVelocityRadPerSec = driveSim.getAngularVelocityRadPerSec();
    inputs.driveAppliedVolts = driveAppliedVolts;
    inputs.driveCurrentAmps = Math.abs(driveSim.getCurrentDrawAmps());

    double turnPositionRad = turnSim.getAngularPositionRad() * (turnInverted ? -1.0 : 1.0);
    double turnVelocityRad = turnSim.getAngularVelocityRadPerSec() * (turnInverted ? -1.0 : 1.0);

    inputs.turnConnected = true;
    inputs.turnEncoderConnected = true;
    inputs.turnAbsolutePosition = new Rotation2d(turnPositionRad);
    inputs.turnPosition = new Rotation2d(turnPositionRad);
    inputs.turnVelocityRadPerSec = turnVelocityRad;
    inputs.turnAppliedVolts = turnAppliedVolts * (turnInverted ? -1.0 : 1.0);
    inputs.turnCurrentAmps = Math.abs(turnSim.getCurrentDrawAmps());

    inputs.odometryTimestamps = new double[] {Timer.getFPGATimestamp()};
    inputs.odometryDrivePositionsRad = new double[] {inputs.drivePositionRad};
    inputs.odometryTurnPositions = new Rotation2d[] {new Rotation2d(turnPositionRad)};
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveClosedLoop = false;
    driveAppliedVolts = output;
  }

  @Override
  public void setTurnOpenLoop(double output) {
    turnClosedLoop = false;
    turnAppliedVolts = output;
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    setDriveVelocity(velocityRadPerSec, 0.0);
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec, double feedforwardVolts) {
    driveClosedLoop = true;
    driveFFVolts = driveKS * Math.signum(velocityRadPerSec)
        + driveKV * velocityRadPerSec + feedforwardVolts;
    driveController.setSetpoint(velocityRadPerSec);
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    turnClosedLoop = true;
    turnController.setSetpoint(rotation.getRadians());
  }

  @Override
  public void setDriveGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    driveController.setPID(kP, kI, kD);
    driveKS = kS;
  }

  @Override
  public void setTurnGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    turnController.setPID(kP, kI, kD);
  }
}
