package frc.robot.sharks;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.units.measure.Angle;

/**
 * Hardware-specific calibration offsets.
 *
 * <p>Values here are measured on the physical robot and must be re-calibrated whenever a module,
 * encoder or sensor is removed, replaced or remounted.
 */
public final class OffsetsConstants {

  /** Driver-station orientation offset. */
  public static final class Driver {
    /** Field-relative "forward" direction as seen by the driver, in degrees. */
    public static final double FRENTE_GRAUS = 0.0;

    private Driver() {}
  }

  /** CANcoder magnet offsets, referenced to the Limelight side (new +X). */
  public static final class Swerve {
    // New front = old right. Add 0.25 rotation to the old sensor angle,
    // wrapping the magnet offset into [-0.5, 0.5). Keep each value with its CAN ID.
    /** Front-left module encoder offset (CANcoder 10). */
    public static final Angle FRENTE_ESQUERDA = Rotations.of(-0.45458984375);

    /** Front-right module encoder offset (CANcoder 12). */
    public static final Angle FRENTE_DIREITA = Rotations.of(-0.116455078125);

    /** Back-left module encoder offset (CANcoder 9). */
    public static final Angle TRAS_ESQUERDA = Rotations.of(0.11328125);

    /** Back-right module encoder offset (CANcoder 11). */
    public static final Angle TRAS_DIREITA = Rotations.of(0.449462890625);

    private Swerve() {}
  }

  /** Limelight calibration relative to the new robot front. */
  public static final class Limelight {
    /** Target horizontal offset (tx) considered "centered", in degrees. */
    public static final double TX_ALVO_GRAUS = 0.0;

    // Converted from the two original .vpr pipelines (forward=-0.065195,
    // right=0.169769, yaw=90 degrees). The UI uses right-positive; WPILib uses left-positive.
    public static final double FRENTE_METROS = 0.66;
    public static final double DIREITA_METROS = 0;
    public static final double ALTURA_METROS = 0.15;
    public static final double ROLL_GRAUS = 0.0;
    public static final double PITCH_GRAUS = 30.0;
    public static final double YAW_GRAUS = 0.0;

    private Limelight() {}
  }

  /** Pigeon 2 mounting orientation relative to the robot frame. */
  public static final class Pigeon {
    public static final Angle YAW = Degrees.of(0.0);
    public static final Angle PITCH = Degrees.of(0.0);
    public static final Angle ROLL = Degrees.of(0.0);

    /**
     * Whether {@link #YAW} is also added in software by {@code Drive}.
     *
     * <p>The mounting yaw is already written to the Pigeon 2 (mount pose), so its output is
     * already corrected. Keep this {@code false} to avoid applying the offset twice. If the robot's
     * heading is off by exactly the mounting yaw on the real robot, flip this value.
     */
    public static final boolean APLICAR_OFFSET_NO_SOFTWARE = true;

    private Pigeon() {}
  }

  private OffsetsConstants() {}
}



// Bruno  e JJ esteve aqui 27/11/2026 20:20 - Não apagar


