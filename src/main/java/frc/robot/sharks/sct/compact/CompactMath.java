package frc.robot.sharks.sct.compact;

import frc.robot.sharks.sct.core.SctMath;
import frc.robot.sharks.sct.core.SctMath.*;
import java.util.List;

/** Pure, conservative cutoff rules. Wheel travel is NOT a physical boundary sensor. */
public final class CompactMath {
  private CompactMath() {}
  public static final double MAX_SPEED_MPS = .75;
  public static final double FIXED_RESERVE_M = .15;
  public static final double RESERVE_SECONDS = .35;
  public static boolean validSettings(double travel,double volts,double seconds) {
    return between(travel,.25,2) && between(volts,.5,2) && between(seconds,.4,1.5);
  }
  private static boolean between(double x,double a,double b){return Double.isFinite(x)&&x>=a&&x<=b;}
  public static double reserve(double speed){return FIXED_RESERVE_M+RESERVE_SECONDS*Math.abs(speed);}
  public static boolean shouldCut(double travel,double speed,double budget){
    return !Double.isFinite(travel)||!Double.isFinite(speed)||!Double.isFinite(budget)||travel+reserve(speed)>=budget;
  }
  public static double voltage(int test,double elapsed,double duration,double limit){
    if(test<0||test>3||!Double.isFinite(elapsed)||!Double.isFinite(duration)||duration<=0||!Double.isFinite(limit)||limit<0||elapsed<0||elapsed>=duration)return 0;
    return (test%2==0?1:-1)*limit*(test<2?SctMath.clamp(elapsed/duration,0,1):1);
  }
  /** Sum absolute increments per wheel, not signed net displacement. */
  public static final class Travel {
    private final double[] last, path;
    private final double circumference;
    public Travel(double[] start,double circumference){
      if(start.length!=4||!Double.isFinite(circumference)||circumference<=0)throw new IllegalArgumentException("invalid geometry");
      for(double v:start)if(!Double.isFinite(v))throw new IllegalArgumentException("invalid encoder");
      last=start.clone();path=new double[4];this.circumference=circumference;
    }
    public double update(double[] position){
      if(position.length!=4)throw new IllegalArgumentException("invalid wheel count");
      for(double v:position)if(!Double.isFinite(v))throw new IllegalArgumentException("invalid encoder");
      double max=0;
      for(int i=0;i<4;i++){path[i]+=Math.abs(position[i]-last[i])*circumference;last[i]=position[i];max=Math.max(max,path[i]);}
      return max;
    }
  }
  public static boolean usableTrace(List<Sample> samples,int test){
    if(test<0||test>3||samples.size()<12)return false;
    double sign=test%2==0?1:-1;
    double min=Double.POSITIVE_INFINITY,max=Double.NEGATIVE_INFINITY;
    int moving=0;
    for(Sample s:samples){
      if(!s.reading().valid())return false;
      double v=sign*s.reading().velocity();
      if(v<-.15)return false;
      if(v>.05)moving++;
      min=Math.min(min,v);max=Math.max(max,v);
    }
    return moving>=8&&max-min>=.12;
  }
  public static Fit estimate(List<List<Sample>> traces){
    // Require independent ramp/pulse in both directions before calling this method.
    return SctMath.fit(traces,Gravity.NONE);
  }
}
