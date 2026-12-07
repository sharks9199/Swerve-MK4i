import frc.robot.sharks.sct.core.SctMath;
import frc.robot.sharks.sct.core.SctMath.*;
import java.util.*;
import frc.robot.sharks.sct.compact.CompactMath;
import frc.robot.sharks.subsystems.swerve.control.DriveFeedforwardUtil;

/** Dependency-free regression test, runnable with javac 17. */
public final class SctSelfTest {
  private static int checks;
  private static void check(boolean v,String message){checks++;if(!v)throw new AssertionError(message);}
  private static void near(double a,double b,double tolerance,String message){check(Math.abs(a-b)<=tolerance,message+": "+a+" vs "+b);}
  public static void main(String[] args){
    check(!new Gains(Double.NaN,0,0,0,0,0,0).valid(),"NaN rejected");
    check(!new Gains(101,0,0,0,0,0,0).valid(),"out of range rejected");
    near(SctMath.wrapRot(.98),-.02,1e-9,"angle wrap");
    near(SctMath.gravity(Gravity.COSINE,.25),0,1e-9,"arm gravity horizontal reference");
    Controller c=new Controller();Gains g=new Gains(5,1,0,0,0,0,0);
    for(int i=0;i<100;i++)near(c.calculate(g,10,0,0,0,0,Gravity.NONE,.02,2,false),2,1e-9,"clamp");
    near(c.calculate(g,0,0,0,0,0,Gravity.NONE,.02,2,false),0,1e-9,"anti-windup");
    List<Sample> s=new ArrayList<>();
    for(int i=0;i<=200;i++){double t=i*.02,y=1-Math.exp(-t*3);s.add(new Sample(t,1,y,new Reading(y,0,.5,2),.5));}
    Metrics m=SctMath.analyze(s,2);check(m.overshoot()<1,"no overshoot");check(m.finalError()<.02,"low error");check(Double.isFinite(m.settling()),"settled");check(m.score()>70,"good score");
    List<Sample> slow=new ArrayList<>();for(int i=0;i<100;i++)slow.add(new Sample(i*.02,1,.5*(1-Math.exp(-i*.02)),new Reading(0,0,.5,2),.5));
    check(Double.isNaN(SctMath.analyze(slow,2).settling()),"not settled");check(SctMath.nextCandidate(g,SctMath.analyze(slow,2),1)==null,"no blind integral adjustment");
    for(Gravity gravity:Gravity.values()){
      List<List<Sample>> traces=new ArrayList<>();
      for(int dir:new int[]{-1,1})for(int pass=0;pass<2;pass++){
        List<Sample> trace=new ArrayList<>();
        for(int i=0;i<150;i++){double t=i*.02;double v=dir*(.2+(pass+1)*.3*t+.15*t*t),a=dir*((pass+1)*.3+.3*t),pos=dir*(.2*t+(pass+1)*.15*t*t+.05*t*t*t);double kg=gravity==Gravity.NONE?0:1.1;double voltage=.22*Math.signum(v)+.8*v+.15*a+kg*SctMath.gravity(gravity,pos);trace.add(new Sample(t,0,v,new Reading(pos,v,voltage,3),voltage));}
        traces.add(trace);
      }
      Fit fit=SctMath.fit(traces,gravity);check(fit.valid(),"fit valid: "+gravity+" "+fit.text());near(fit.kS(),.22,.0001,"kS");near(fit.kV(),.8,.0001,"kV");near(fit.kA(),.15,.0001,"kA");near(fit.kG(),gravity==Gravity.NONE?0:1.1,.0001,"kG");
      check(!SctMath.fit(List.of(traces.get(0)),gravity).valid(),"reject only one direction");
    }
    Reference beginning=SctMath.smoothReference(0,1,0,2),middle=SctMath.smoothReference(0,1,1,2),ending=SctMath.smoothReference(0,1,2,2);
    near(beginning.value(),0,1e-9,"profile starts at current measurement");near(beginning.rate(),0,1e-9,"profile starts at rest");near(middle.value(),.5,1e-9,"profile midpoint");near(ending.value(),1,1e-9,"profile reaches target");near(ending.rate(),0,1e-9,"profile ends at rest");near(ending.acceleration(),0,1e-9,"profile ends without acceleration");
    List<Sample> profile=new ArrayList<>();for(int i=0;i<=200;i++){double t=i*.02;Reference ref=SctMath.smoothReference(0,1,t,2);profile.add(new Sample(t,ref.value(),ref.value(),new Reading(ref.value(),ref.rate(),.5,2),.5));}
    Metrics tracking=SctMath.analyzeTracking(profile,2,2);near(tracking.rms(),0,1e-9,"perfect profile tracking");near(tracking.settling(),0,1e-9,"profile settling after motion");
    check(CompactMath.validSettings(.75,1.5,1),"compact defaults accepted");
    check(!CompactMath.validSettings(Double.NaN,1,1),"compact NaN rejected");
    check(!CompactMath.validSettings(.2,1,1),"compact short budget rejected");
    check(!CompactMath.validSettings(1,2.01,1),"compact excess voltage rejected");
    check(!CompactMath.validSettings(1,1,1.51),"compact excess duration rejected");
    near(CompactMath.voltage(0,.5,1,2),1,1e-9,"ramp forward");
    near(CompactMath.voltage(1,.5,1,2),-1,1e-9,"ramp reverse");
    near(CompactMath.voltage(2,.2,1,2),2,1e-9,"pulse forward");
    near(CompactMath.voltage(3,.2,1,2),-2,1e-9,"pulse reverse");
    near(CompactMath.voltage(3,1,1,2),0,1e-9,"pulse timeout");
    near(CompactMath.voltage(4,.2,1,2),0,1e-9,"invalid test no voltage");
    check(!CompactMath.shouldCut(.1,.1,.75),"room available");
    check(CompactMath.shouldCut(.45,.6,.75),"preventive stop margin");
    check(CompactMath.shouldCut(Double.NaN,.1,.75),"nonfinite cutoff");
    check(CompactMath.shouldCut(.7,0,.75),"fixed margin cutoff");
    var travel=new CompactMath.Travel(new double[]{0,0,0,0},.3);
    near(travel.update(new double[]{1,.5,.8,.9}),.3,1e-9,"maximum wheel travel");
    near(travel.update(new double[]{0,.5,.8,.9}),.6,1e-9,"return cannot cancel travel");
    near(travel.update(new double[]{0,-2,.8,.9}),.9,1e-9,"each wheel accumulated independently");
    check(!CompactMath.usableTrace(List.of(),0),"empty trace rejected");
    List<Sample> compactTrace=new ArrayList<>();
    for(int i=0;i<20;i++)compactTrace.add(new Sample(i*.02,0,i*.02,new Reading(0,i*.02,1,2),1));
    check(CompactMath.usableTrace(compactTrace,0),"excited compact pass");
    check(!CompactMath.usableTrace(compactTrace,1),"opposite motion rejected");
    check(!CompactMath.usableTrace(compactTrace.subList(0,10),0),"short trace rejected");
    check(!CompactMath.estimate(List.of(compactTrace)).valid(),"one direction no fit");
    double model=DriveFeedforwardUtil.voltsPerNewton(12,7.09,.0482,6.75);
    near(model,12*.0482/(7.09*6.75),1e-12,"force torque voltage coefficient");
    near(DriveFeedforwardUtil.voltsPerNewton(12,0,.0482,6.75),0,0,"invalid motor");
    near(DriveFeedforwardUtil.voltsPerNewton(12,7.09,.0482,Double.NaN),0,0,"invalid ratio");
    double[] forceVolts=DriveFeedforwardUtil.calcularVoltsForca(new double[]{100,100,-100,Double.NaN},new double[]{0,100,0,1},new double[]{0,Math.PI/2,0,0},model,2,true);
    near(forceVolts[0],100*model,1e-9,"forward force");
    near(forceVolts[1],100*model,1e-9,"lateral force projection");
    near(forceVolts[2],-100*model,1e-9,"braking force");
    near(forceVolts[3],0,0,"invalid force");
    near(DriveFeedforwardUtil.calcularVoltsForca(new double[]{10000,0,0,0},new double[4],new double[4],model,2,true)[0],2,0,"positive clamp");
    near(DriveFeedforwardUtil.calcularVoltsForca(new double[]{-10000,0,0,0},new double[4],new double[4],model,2,true)[0],-2,0,"negative clamp");
    near(DriveFeedforwardUtil.calcularVoltsForca(new double[]{100},new double[4],new double[4],model,2,true)[0],0,0,"bad module count");
    near(DriveFeedforwardUtil.calcularVoltsForca(new double[]{100,0,0,0},new double[4],new double[4],model,2,false)[0],0,0,"disabled force FF");
    near(DriveFeedforwardUtil.alinharVolts(1,true,.5,-1),-.5,0,"flip and cosine");
    near(DriveFeedforwardUtil.alinharVolts(-1,true,1,-1),1,0,"braking sign flip");
    near(DriveFeedforwardUtil.alinharVolts(1,false,0,1),0,0,"perpendicular wheel");
    near(DriveFeedforwardUtil.alinharVolts(1,false,1,0),0,0,"explicit zero");
    near(DriveFeedforwardUtil.alinharVolts(Double.NaN,false,1,1),0,0,"invalid voltage");
    check(DriveFeedforwardUtil.allowed(true,true,1,.01,.01,.05,.1,false),"nominal FF allowed");
    check(!DriveFeedforwardUtil.allowed(true,false,1,0,0,.05,.1,false),"not teleop");
    check(!DriveFeedforwardUtil.allowed(false,true,1,0,0,.05,.1,false),"disabled FF");
    check(!DriveFeedforwardUtil.allowed(true,true,.8,0,0,.05,.1,false),"derating");
    check(!DriveFeedforwardUtil.allowed(true,true,1,.08,0,.05,.1,false),"linear limit");
    check(!DriveFeedforwardUtil.allowed(true,true,1,0,.2,.05,.1,false),"angular limit");
    check(!DriveFeedforwardUtil.allowed(true,true,1,0,0,.05,.1,true),"wheel desaturation");
    check(!DriveFeedforwardUtil.allowed(true,true,1,Double.NaN,0,.05,.1,false),"invalid request");
    System.out.println("SCT self-test: "+checks+" assertions passed.");
  }
}
