package frc.robot.sharks.sct.compact;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.generated.TunerConstants;
import frc.robot.sharks.Constants;
import frc.robot.sharks.sct.core.SctMath;
import frc.robot.sharks.sct.core.SctMath.*;
import frc.robot.sharks.subsystems.swerve.Drive;
import java.util.*;
import org.littletonrobotics.junction.Logger;

/** Separate, manual-pass compact identification of the four drive wheels. No automatic return. */
public final class CompactSysId {
  private static final String ROOT="SCT/CompactSysId/";
  private static final String[] MODULES={"FL","FR","BL","BR"};
  private static final double CIRCUMFERENCE=2*Math.PI*TunerConstants.FrontLeft.WheelRadius;
  private final Drive drive;
  private final Run run;
  // Each test type keeps up to three accepted passes, independently for each wheel.
  private final List<Deque<List<List<Sample>>>> passes=new ArrayList<>();
  public CompactSysId(Drive drive){
    this.drive=drive;run=new Run();for(int i=0;i<4;i++)passes.add(new ArrayDeque<>());
    num("Test",0);num("TravelLimitM",.75);num("VoltageLimit",1.5);num("Duration",1.0);
    flag("Abort",false);flag("Allowed",false);flag("Running",false);flag("FitValid",false);
    text("Instructions","0=Rampa + | 1=Rampa - | 2=Pulso + | 3=Pulso - | Alinhe rodas, isole area e segure LB+RB.");
    text("Status","IDLE");text("Diagnosis","Comece em repouso; uma passagem por comando. Reposicione manualmente com robo desabilitado.");
    text("Fit","Sem dados");text("Progress","0/4 tipos aceitos");
    for(String k:new String[]{"TravelM","RemainingM","ReserveM","SpeedMps","Voltage","RequestedVoltage","Elapsed","Samples","FitKS","FitKV","FitKA","FitR2","FitRMSE"})num(k,0);
    for(String m:MODULES){num(m+"SpeedMps",0);num(m+"Voltage",0);}
    SmartDashboard.putData(ROOT+"Run",Commands.runOnce(() -> {
      if (drive.sctAllowed() && !run.isScheduled()) run.schedule();
      else if (!run.isScheduled()) text("Status", "Bloqueado: habilite TEST e segure LB+RB.");
    }).ignoringDisable(true));
    SmartDashboard.putData(ROOT+"Reset",Commands.runOnce(this::reset).ignoringDisable(true));
  }
  public void periodic(){flag("Allowed",drive.sctAllowed());}
  public void cancel(){run.cancel();}
  private void reset(){if(run.isScheduled())return;for(var p:passes)p.clear();clearFit();text("Progress","0/4 tipos aceitos");text("Diagnosis","Sessao zerada. Repita os quatro tipos nas mesmas condicoes.");}
  private void clearFit(){flag("FitValid",false);text("Fit","Sem candidato valido");for(String k:new String[]{"FitKS","FitKV","FitKA","FitR2","FitRMSE"})num(k,0);}
  private static void num(String k,double v){SmartDashboard.putNumber(ROOT+k,v);}
  private static void flag(String k,boolean v){SmartDashboard.putBoolean(ROOT+k,v);}
  private static void text(String k,String v){SmartDashboard.putString(ROOT+k,v);}
  private static double get(String k){return SmartDashboard.getNumber(ROOT+k,Double.NaN);}
  private static boolean aborted(){return SmartDashboard.getBoolean(ROOT+"Abort",false);}
  private static double[] positions(Reading[] r){return Arrays.stream(r).mapToDouble(Reading::position).toArray();}
  private static double speed(Reading[] r){return Arrays.stream(r).mapToDouble(x->Math.abs(x.velocity())*CIRCUMFERENCE).max().orElse(Double.NaN);}
  private static boolean valid(Reading[] r){return r.length==4&&Arrays.stream(r).allMatch(Reading::valid);}
  private static boolean aligned(Reading[] turns){return valid(turns)&&Arrays.stream(turns).allMatch(r->Math.abs(SctMath.wrapRot(r.position()))<=5.0/360&&Math.abs(r.velocity())<=.10);}
  private static boolean currents(Reading[] wheels,Reading[] turns){
    return Arrays.stream(wheels).allMatch(r->Math.abs(r.current())<=Constants.Swerve.LIMITE_CORRENTE_TRACAO_AMPERES)
        &&Arrays.stream(turns).allMatch(r->Math.abs(r.current())<=Constants.Swerve.LIMITE_CORRENTE_DIRECAO_AMPERES);
  }
  private final class Run extends Command {
    private int test;
    private double budget,limit,duration,start,last,stopTime,settledSince,headingStart;
    private boolean done,started,coasting,accepted;
    private String reason;
    private CompactMath.Travel travel;
    private List<List<Sample>> samples;
    Run(){addRequirements(drive);setName("SCT Compact SysId");}
    @Override public void initialize(){
      done=started=coasting=accepted=false;reason="";flag("Running",false);clearFit();
      num("Samples",0);num("TravelM",0);num("RequestedVoltage",0);num("Elapsed",0);
      double t=get("Test");budget=get("TravelLimitM");limit=get("VoltageLimit");duration=get("Duration");
      if(!drive.sctAllowed()||aborted()){fail("Bloqueado: TEST, LB+RB, joysticks neutros, sensores e Abort desativado.");return;}
      if(!Double.isFinite(t)||t!=Math.rint(t)||t<0||t>3||!CompactMath.validSettings(budget,limit,duration)){fail("Parametros invalidos: 0.25-2 m, 0.5-2 V, 0.4-1.5 s, teste 0-3.");return;}
      test=(int)t;
      Reading[] wheels=drive.sctRead(false),turns=drive.sctRead(true);
      if(!valid(wheels)||!aligned(turns)||!currents(wheels,turns)||speed(wheels)>.03){fail("Alinhe as quatro rodas a 0 grau e pare completamente antes do teste.");return;}
      headingStart=drive.getRawGyroRotation().getRotations();if(!Double.isFinite(headingStart)){fail("Heading invalido.");return;}
      travel=new CompactMath.Travel(positions(wheels),CIRCUMFERENCE);
      samples=new ArrayList<>();for(int i=0;i<4;i++)samples.add(new ArrayList<>());
      start=last=Timer.getFPGATimestamp();settledSince=Double.NaN;started=true;flag("Running",true);text("Status","EXECUTANDO");
      text("Diagnosis","Amostrando em malha aberta; limite de percurso estimado por encoders.");
      Logger.recordOutput(ROOT+"Settings",new double[]{test,budget,limit,duration});
    }
    @Override public void execute(){
      if(done)return;
      double now=Timer.getFPGATimestamp(),dt=now-last;
      if(!drive.sctAllowed()||aborted()){fail("Autorizacao perdida ou Abort.");return;}
      if(dt>=0&&dt<.001)return;
      last=now;if(!Double.isFinite(dt)||dt<0||dt>.08){fail("Intervalo de controle invalido.");return;}
      Reading[] wheels=drive.sctRead(false),turns=drive.sctRead(true);
      if(!valid(wheels)||!valid(turns)||!currents(wheels,turns)){fail("Sensores ou corrente fora do limite.");return;}
      double distance=travel.update(positions(wheels)),v=speed(wheels),elapsed=now-start;
      double heading=drive.getRawGyroRotation().getRotations();
      num("TravelM",distance);num("RemainingM",Math.max(0,budget-distance));num("ReserveM",CompactMath.reserve(v));num("SpeedMps",v);num("Elapsed",elapsed);num("Voltage",wheels[0].voltage());
      for(int i=0;i<4;i++){num(MODULES[i]+"SpeedMps",wheels[i].velocity()*CIRCUMFERENCE);num(MODULES[i]+"Voltage",wheels[i].voltage());}
      Logger.recordOutput(ROOT+"TravelM",distance);Logger.recordOutput(ROOT+"SpeedMps",v);Logger.recordOutput(ROOT+"AppliedVolts",Arrays.stream(wheels).mapToDouble(Reading::voltage).toArray());
      Logger.recordOutput(ROOT+"WheelRot",positions(wheels));Logger.recordOutput(ROOT+"WheelRotPerSec",Arrays.stream(wheels).mapToDouble(Reading::velocity).toArray());
      Logger.recordOutput(ROOT+"Current",Arrays.stream(wheels).mapToDouble(Reading::current).toArray());
      if(distance>=budget){fail("Limite de percurso atingido/ultrapassado. Dados descartados; aumente margem fisica, nao a tensao.");return;}
      if(v>CompactMath.MAX_SPEED_MPS||!Double.isFinite(heading)||Math.abs(SctMath.wrapRot(heading-headingStart))>5.0/360){fail("Velocidade ou desvio angular excessivo.");return;}
      if(!aligned(turns)){fail("Perda de alinhamento das rodas.");return;}
      if(!coasting&&(elapsed>=duration||v>=.55||CompactMath.shouldCut(distance,v,budget))){
        coasting=true;stopTime=now;reason=elapsed>=duration?"Tempo de excitacao concluido":v>=.55?"Corte preventivo por velocidade":"Corte preventivo por percurso";text("Status","AGUARDANDO PARADA");
      }
      if(coasting){
        drive.sctStop();num("RequestedVoltage",0);Logger.recordOutput(ROOT+"RequestedVoltage",0.0);
        if(v<=.03){if(!Double.isFinite(settledSince))settledSince=now;if(now-settledSince>=.20){accepted=true;done=true;}}
        else settledSince=Double.NaN;
        if(!done&&now-stopTime>1.5)fail("Nao parou dentro do tempo de observacao.");
        return;
      }
      double request=CompactMath.voltage(test,elapsed,duration,limit);double[] dv=new double[4],tv=new double[4];
      Arrays.fill(dv,request);
      for(int i=0;i<4;i++){
        Reading r=wheels[i];samples.get(i).add(new Sample(elapsed,0,r.velocity(),r,request));
        tv[i]=SctMath.clamp(-12*SctMath.wrapRot(turns[i].position())-.3*turns[i].velocity(),-1.5,1.5);
      }
      num("Samples",samples.get(0).size());num("RequestedVoltage",request);Logger.recordOutput(ROOT+"RequestedVoltage",request);drive.sctApply(dv,tv);
    }
    private void fail(String why){reason=why;accepted=false;done=true;if(started)drive.sctStop();}
    @Override public boolean isFinished(){return done;}
    @Override public void end(boolean interrupted){
      if(started)drive.sctStop();flag("Running",false);num("RequestedVoltage",0);
      if(interrupted||!accepted){text("Status","ABORTADO");text("Diagnosis",interrupted?"Interrompido; dados desta passagem descartados.":reason);return;}
      if(samples.stream().anyMatch(s->!CompactMath.usableTrace(s,test))){text("Status","DADOS INSUFICIENTES");text("Diagnosis",reason+"; excitacao insuficiente em uma ou mais rodas. Repita em area maior ou use SysId convencional.");return;}
      var group=passes.get(test);group.addLast(samples.stream().map(List::copyOf).toList());while(group.size()>3)group.removeFirst();
      text("Status","PASSAGEM ACEITA");text("Diagnosis",reason+"; dados acumulados. Reposicione manualmente e selecione proximo teste.");evaluate();
    }
  }
  private void evaluate(){
    int complete=0;StringBuilder progress=new StringBuilder();for(int t=0;t<4;t++){int n=passes.get(t).size();if(n>0)complete++;progress.append(t).append(": ").append(n).append(" | ");}
    text("Progress",complete+"/4 tipos aceitos | "+progress);
    if(complete<4){text("Fit","Complete os quatro tipos; nenhum candidato ainda.");return;}
    StringBuilder report=new StringBuilder();boolean all=true;Fit first=null;
    for(int i=0;i<4;i++){
      List<List<Sample>> traces=new ArrayList<>();for(var type:passes)for(var pass:type)traces.add(pass.get(i));
      Fit fit=CompactMath.estimate(traces);if(i==0)first=fit;all&=fit.valid();report.append(MODULES[i]).append(": ").append(fit.text()).append("\n");
    }
    text("Fit",report.toString());flag("FitValid",all);Logger.recordOutput(ROOT+"Fit",report.toString());
    if(all&&first!=null){num("FitKS",first.kS());num("FitKV",first.kV());num("FitKA",first.kA());num("FitR2",first.r2());num("FitRMSE",first.rmse());text("Diagnosis","Candidatos FF por modulo (V, wheel rot/s e rot/s²); valide em teste independente. Nada aplicado.");}
    else text("Diagnosis","Ajuste insuficiente em algum modulo. Repita com variacao de velocidade/aceleracao, ou use SysId convencional.");
  }
}
