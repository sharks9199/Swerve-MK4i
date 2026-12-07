package frc.robot.sharks.sct.mechanisms;

import frc.robot.sharks.Constants;
import frc.robot.sharks.sct.core.Lab;
import frc.robot.sharks.sct.core.SctMath;
import frc.robot.sharks.sct.core.SctMath.*;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.List;
import java.util.function.BooleanSupplier;

/** Isolated simulated bench. Intentionally has NO hardware actuator adapter in this release. */
public final class MechanismLab extends Lab {
  private static final List<Profile> PROFILES=List.of(
      new Profile("Elevator (SIM)","m",true,false,Gravity.CONSTANT,.35,1.4,6,.12,new Gains(12,0,1,.15,2,.2,1.5)),
      new Profile("Arm/Wrist (SIM)","rot",true,false,Gravity.COSINE,.15,.8,6,.06,new Gains(20,0,2,.15,3,.35,1.5)),
      new Profile("Shooter/Flywheel (SIM)","rot",false,false,Gravity.NONE,40,65,8,12,new Gains(.3,0,0,.15,.12,.03,0)),
      new Profile("Intake/Feeder (SIM)","rot",false,false,Gravity.NONE,20,35,6,8,new Gains(.4,0,0,.25,.2,.05,0)),
      new Profile("Climber (SIM)","m",true,false,Gravity.CONSTANT,.20,1,6,.08,new Gains(15,0,2,.25,4,.5,2)));
  private final DriveLock lock;
  private Profile profile;
  private int id;
  private double position,velocity,voltage,current,load,ks,kv,ka,kg;
  /** No mechanism is registered as real; the lock only keeps the drivetrain idle. */
  public interface DriveLock {void stop();}
  public MechanismLab(Subsystem requirement,BooleanSupplier deadman,DriveLock lock){super("SCT/Mechanisms",PROFILES,deadman,requirement);this.lock=lock;publish();num("LoadFactor",1);num("GravityVolts",0);num("Acceleration",0);num("Position",0);num("Velocity",0);text("Model","Bancada simulada independente; nao envia tensao a mecanismos reais.");}
  @Override protected String configurationKey(){return "load="+load;}
  @Override protected boolean platformAllowed(){return Constants.MODO_ATUAL==Constants.Mode.SIM;}
  @Override protected void begin(Profile p,int i){
    lock.stop();profile=p;id=i;velocity=voltage=current=0;
    load=edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getNumber(root+"/LoadFactor",1);
    if(!Double.isFinite(load)||load<.5||load>2)load=1;
    double[][] models={{.22,3,1.0,1.6},{.18,5,1.8,1.9},{.23,.15,.05,0},{.35,.25,.07,0},{.30,5,1.6,2.2}};
    ks=models[i][0];kv=models[i][1];ka=models[i][2]*load;kg=models[i][3]*load;
    position=i==1?.10:(p.position()?.5:0);
    text("Model","SIM | carga relativa "+load+" | modelo V=kS sign(v)+kV v+kA a+kG f(q)");
  }
  @Override protected boolean prepare(double dt){return true;}
  @Override protected Reading[] read(){return new Reading[]{new Reading(position,velocity,voltage,current)};}
  @Override protected String fault(Profile p,Reading[] r){
    if(Math.abs(velocity)>p.maxSpeed()||current>60)return "SIM: velocidade/corrente acima do limite.";
    if(p.position()&&(position<(id==1?-.20:0)||position>(id==1?.35:1.0)))return "SIM: limite de posicao atingido; reduza tensao ou duracao.";
    return null;
  }
  @Override protected void apply(double[] volts,double dt){
    voltage=volts[0];double gravity=kg*SctMath.gravity(profile.gravity(),position);
    double net=voltage-gravity-kv*velocity;
    double friction=Math.abs(velocity)<.002?SctMath.clamp(net,-ks,ks):ks*Math.signum(velocity);
    double acceleration=(net-friction)/ka;
    velocity+=acceleration*dt;position+=velocity*dt;
    current=Math.abs(voltage-kv*velocity)*5; // illustrative, not a measured motor model
    num("GravityVolts",gravity);num("Acceleration",acceleration);num("Position",position);num("Velocity",velocity);
  }
  @Override protected void stop(){voltage=0;velocity=0;lock.stop();}
  @Override protected String channelName(int i){return "SIM";}
}
