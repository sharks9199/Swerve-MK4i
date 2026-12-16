package frc.robot.sharks.subsystems.swerve.module;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/** Hardware abstraction for a single swerve module (drive motor, turn motor and encoder). */
public interface ModuleIO {

  /** Module inputs logged by AdvantageKit. */
  @AutoLog
  public static class ModuleIOInputs {

    public boolean driveConnected = false;
    public double drivePositionRad = 0.0;
    public double rawDriveRotations = 0.0;
    public double rawTurnRotations = 0.0;
    public double driveVelocityRadPerSec = 0.0;
    public double driveAppliedVolts = 0.0;
    public double driveCurrentAmps = 0.0;

    public boolean turnConnected = false;
    public boolean turnEncoderConnected = false;
    public Rotation2d turnAbsolutePosition = new Rotation2d();
    public Rotation2d turnPosition = new Rotation2d();
    public double turnVelocityRadPerSec = 0.0;
    public double turnAppliedVolts = 0.0;
    public double turnCurrentAmps = 0.0;

    public double[] odometryTimestamps = new double[] {};
    public double[] odometryDrivePositionsRad = new double[] {};
    public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
  }

  /** Reaplica configuracao pendente somente com o robo desabilitado. */
  public default boolean recoverConfiguration() { return false; }

  /** Refreshes the given inputs with the latest module data. */
  public default void updateInputs(ModuleIOInputs inputs) {}

  /** Runs the drive motor in open loop (volts or amps, depending on the configured output). */
  public default void setDriveOpenLoop(double output) {}

  /** Runs the turn motor in open loop (volts or amps, depending on the configured output). */
  public default void setTurnOpenLoop(double output) {}

  /** Runs the drive motor in closed-loop velocity control, in rad/s. */
  public default void setDriveVelocity(double velocityRadPerSec) {}

  /** Optional additive feedforward voltage for velocity mode; ignored by legacy IO. */
  public default void setDriveVelocity(double velocityRadPerSec, double feedforwardVolts) {
    setDriveVelocity(velocityRadPerSec);
  }

  /** Runs the turn motor in closed-loop position control. */
  public default void setTurnPosition(Rotation2d rotation) {}

  /** Atualiza ao vivo os ganhos do controle de velocidade da tracao (TunablePID). */
  public default void setDriveGains(
      double kP, double kI, double kD, double kS, double kV, double kA) {}

  /** Atualiza ao vivo os ganhos do controle de posicao da direcao (TunablePID). */
  public default void setTurnGains(
      double kP, double kI, double kD, double kS, double kV, double kA) {}
}
