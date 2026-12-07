package frc.robot.sharks.sct.swerve;

import frc.robot.sharks.sct.core.Lab;
import frc.robot.sharks.sct.core.SctMath;
import frc.robot.sharks.sct.core.SctMath.*;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.Constants;
import frc.robot.generated.TunerConstants;
import java.util.List;
import java.util.function.BooleanSupplier;

/** Four-drive straight-line tests and individual steering tests, voltage limited. */
public final class SwerveLab extends Lab {
  private final Drive drive;
  private boolean steer;
  private int module;
  private double origin;
  private static Gains driveGains() {
    var g=TunerConstants.FrontLeft.DriveMotorGains;
    return new Gains(g.kP,g.kI,g.kD,g.kS,g.kV,g.kA,0);
  }
  private static Gains steerGains() {
    var g=TunerConstants.FrontLeft.SteerMotorGains;
    return new Gains(g.kP,g.kI,g.kD,g.kS,g.kV,g.kA,0);
  }
  private static List<Profile> profiles() {
    return List.of(new Profile("Drive ALL (FL FR BL BR)","wheel rot",false,false,Gravity.NONE,3,5,3,1,driveGains()),
      steering("Steer FL"),steering("Steer FR"),steering("Steer BL"),steering("Steer BR"));
  }
  private static Profile steering(String name){return new Profile(name,"module rot",true,true,Gravity.NONE,.15,2,2,.04,steerGains());}
  public SwerveLab(Drive drive,BooleanSupplier deadman){super("SCT/Swerve",profiles(),deadman,drive);this.drive=drive;publish();}
  @Override protected boolean platformAllowed(){return drive.sctAllowed();}
  @Override protected void begin(Profile p,int index){steer=index>0;module=Math.max(0,index-1);drive.sctStop();origin=drive.sctRead(true)[module].position();}
  @Override protected boolean prepare(double dt){
    for(Reading r:drive.sctRead(false))if(Math.abs(r.velocity())>.10){drive.sctStop();return false;}
    if(steer)return Math.abs(read()[0].velocity())<.10;
    Reading[] turns=drive.sctRead(true); double[] output=alignment(turns);
    drive.sctApply(new double[4],output);
    for(Reading r:turns)if(Math.abs(SctMath.wrapRot(r.position()))>5.0/360||Math.abs(r.velocity())>.10)return false;
    return true;
  }
  private double[] alignment(Reading[] turns){double[] out=new double[4];for(int i=0;i<4;i++)out[i]=SctMath.clamp(-12*SctMath.wrapRot(turns[i].position())-.3*turns[i].velocity(),-1.5,1.5);return out;}
  @Override protected Reading[] read(){Reading[] all=drive.sctRead(steer);return steer?new Reading[]{all[module]}:all;}
  @Override protected String fault(Profile p,Reading[] readings){
    for(Reading r:drive.sctRead(false))if(!r.valid()||Math.abs(r.current())>Constants.Swerve.LIMITE_CORRENTE_TRACAO_AMPERES||Math.abs(r.velocity())>p.maxSpeed())return "Tracao: sensor, corrente ou velocidade fora do limite.";
    for(Reading r:drive.sctRead(true))if(!r.valid()||Math.abs(r.current())>Constants.Swerve.LIMITE_CORRENTE_DIRECAO_AMPERES||Math.abs(r.velocity())>2)return "Direcao: sensor, corrente ou velocidade fora do limite.";
    if(steer&&Math.abs(SctMath.wrapRot(readings[0].position()-origin))>.20)return "Direcao: limite de curso SCT (0.20 rot).";
    return null;
  }
  @Override protected void apply(double[] volts,double dt){
    if(steer){double[] turn=new double[4];turn[module]=volts[0];drive.sctApply(new double[4],turn);}
    else {Reading[] turns=drive.sctRead(true);for(Reading r:turns)if(Math.abs(SctMath.wrapRot(r.position()))>5.0/360){throw new IllegalStateException("Perda de alinhamento");}drive.sctApply(volts,alignment(turns));}
  }
  @Override protected void stop(){drive.sctStop();}
  @Override protected String channelName(int i){return new String[]{"FL","FR","BL","BR"}[steer?module:i];}
}
