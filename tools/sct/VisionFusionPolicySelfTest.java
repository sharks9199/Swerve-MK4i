import frc.robot.sharks.subsystems.vision.VisionFusionPolicy;
public final class VisionFusionPolicySelfTest {
  static int checks;
  static void check(boolean ok) { checks++; if (!ok) throw new AssertionError("check "+checks); }
  public static void main(String[] args) {
    for (boolean valid : new boolean[]{false,true}) for (boolean close : new boolean[]{false,true})
      for (boolean heading : new boolean[]{false,true}) for (boolean mt2 : new boolean[]{false,true}) {
        check(VisionFusionPolicy.preferMegaTag1(valid,close,heading,mt2)==(valid&&(close||heading||!mt2)));
      }
    check(VisionFusionPolicy.trustedHeading(true,2,5,.2,2.5,.15));
    check(VisionFusionPolicy.trustedHeading(true,1,2.5,.15,2.5,.15));
    check(!VisionFusionPolicy.trustedHeading(true,1,2.51,.1,2.5,.15));
    check(!VisionFusionPolicy.trustedHeading(true,1,2,.151,2.5,.15));
    check(!VisionFusionPolicy.trustedHeading(true,1,2,-1,2.5,.15));
    check(!VisionFusionPolicy.trustedHeading(false,2,2,.1,2.5,.15));
    check(!VisionFusionPolicy.trustedHeading(true,0,2,.1,2.5,.15));
    check(!VisionFusionPolicy.trustedHeading(true,2,Double.NaN,.1,2.5,.15));
    System.out.println("VisionFusionPolicy self-test: "+checks+" assertions passed.");
  }
}
