package frc.robot.sharks.subsystems.vision;

/** A reliable independent heading measurement must not lose priority to a yaw-dependent pose. */
public final class VisionFusionPolicy {
  private VisionFusionPolicy() {}
  public static boolean preferMegaTag1(boolean mt1Valid, boolean mt1Close, boolean mt1Heading, boolean mt2Valid) {
    return mt1Valid && (mt1Heading || mt1Close || !mt2Valid);
  }
  public static boolean trustedHeading(boolean idsValid, int count, double distance, double ambiguity,
      double singleDistanceMax, double singleAmbiguityMax) {
    return idsValid && count >= 1 && Double.isFinite(distance) && distance > 0 && (count >= 2 ||
        (distance <= singleDistanceMax && Double.isFinite(ambiguity) && ambiguity >= 0 && ambiguity <= singleAmbiguityMax));
  }
}
