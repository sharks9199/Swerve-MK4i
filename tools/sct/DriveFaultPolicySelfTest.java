import frc.robot.sharks.subsystems.swerve.control.DriveFaultPolicy;
import frc.robot.sharks.subsystems.swerve.control.DriveSafety;
public final class DriveFaultPolicySelfTest {
  static int checks;
  static void check(boolean ok) { checks++; if (!ok) throw new AssertionError("check " + checks); }
  public static void main(String[] args) {
    var w = new DriveFaultPolicy.ModuleWatchdog();
    check(w.update(false,true,0,.15)); // do not permit startup without healthy modules
    check(!w.update(true,true,1,.15));
    check(!w.update(false,true,1.02,.15));
    check(!w.update(false,true,1.14,.15));
    check(!w.update(true,true,1.15,.15)); // transient recovered, no stop
    check(!w.update(false,true,1.16,.15));
    check(w.update(false,true,1.31,.15)); // sustained loss
    check(w.update(true,false,1.32,.15)); // invalid sensor values immediate
    check(!w.update(true,true,1.33,.15));
    check(w.update(false,true,1.1,.15)); // clock regression
    check(w.update(true,true,Double.NaN,.15));
    check(DriveFaultPolicy.modulesHealthy(new boolean[]{true,true,true,true}));
    check(!DriveFaultPolicy.modulesHealthy(new boolean[]{true,false,true,true}));
    check(!DriveFaultPolicy.modulesHealthy(null));
    check(!DriveFaultPolicy.hardStop(false,false,false,false,false));
    check(DriveFaultPolicy.hardStop(true,false,false,false,false));
    check(DriveFaultPolicy.hardStop(false,true,false,false,false));
    check(DriveFaultPolicy.hardStop(false,false,true,false,false));
    check(DriveFaultPolicy.hardStop(false,false,false,true,false));
    check(DriveFaultPolicy.hardStop(false,false,false,false,true));
    var latch = new DriveSafety();
    latch.update(false,true,1); check(!latch.blocked());
    // Only actual stop-worthy fault reaches the latch, diagnostic warning never does.
    latch.update(DriveFaultPolicy.hardStop(false,false,false,false,false),true,1.02); check(!latch.blocked());
    latch.update(true,true,2); check(latch.blocked()); check(latch.latched());
    latch.update(false,true,3); check(latch.blocked()); check(!latch.rearm(3.2,.5,true));
    check(latch.rearm(3.6,.5,true)); check(!latch.blocked());
    System.out.println("DriveFaultPolicy self-test: "+checks+" assertions passed.");
  }
}
