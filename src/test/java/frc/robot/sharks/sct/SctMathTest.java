package frc.robot.sharks.sct;
import frc.robot.sharks.sct.core.SctMath;
import frc.robot.sharks.sct.core.SctMath.*;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;
import java.util.*;
class SctMathTest {
  @Test void wrapsAndCompensatesGravity(){assertEquals(-.02,SctMath.wrapRot(.98),1e-9);assertEquals(0,SctMath.gravity(Gravity.COSINE,.25),1e-9);assertEquals(1,SctMath.gravity(Gravity.CONSTANT,.8),1e-9);}
  @Test void rejectsInvalidGains(){assertFalse(new Gains(Double.NaN,0,0,0,0,0,0).valid());assertFalse(new Gains(-1,0,0,0,0,0,0).valid());}
  @Test void saturatedIntegralDoesNotWindUp(){Controller c=new Controller();Gains g=new Gains(4,1,0,0,0,0,0);for(int j=0;j<100;j++)assertEquals(2,c.calculate(g,10,0,0,0,0,Gravity.NONE,.02,2,false),1e-9);assertEquals(0,c.calculate(g,0,0,0,0,0,Gravity.NONE,.02,2,false),1e-9);}
  @Test void poorDataCannotProduceFeedforward(){assertFalse(SctMath.fit(List.of(),Gravity.NONE).valid());}
  @Test void identifiesSettlingAndNegativeStep(){List<Sample> list=new ArrayList<>();for(int i=0;i<=200;i++){double t=i*.02,v=-(1-Math.exp(-3*t));list.add(new Sample(t,-1,v,new Reading(0,v,-1,2),-1));}Metrics m=SctMath.analyze(list,2);assertTrue(Double.isFinite(m.settling()));assertEquals(0,m.overshoot(),1e-9);assertTrue(m.finalError()<.02);}
}
