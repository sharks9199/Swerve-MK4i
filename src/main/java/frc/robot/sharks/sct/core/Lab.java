package frc.robot.sharks.sct.core;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.sharks.sct.core.SctMath.*;
import java.util.*;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/** Common bench runner. Gains are snapshotted; a run never modifies competition gains. */
public abstract class Lab {
  public record Profile(String name,String unit,boolean position,boolean circular,Gravity gravity,
                        double maxStep,double maxSpeed,double maxVoltage,double defaultStep,Gains defaults) {}
  public enum Test { STEP, RAMP_FORWARD, RAMP_REVERSE, DYNAMIC_FORWARD, DYNAMIC_REVERSE, PROFILE }
  protected final String root;
  private final List<Profile> profiles;
  private final BooleanSupplier deadman;
  private final Command command;
  private int selected=-1;
  private final Map<String,List<List<Sample>>> traces=new HashMap<>();
  private final Map<String,Double> best=new HashMap<>();
  private final Map<String,String> bestDetails=new HashMap<>();
  private Gains suggestion;
  private int suggestionProfile=-1;
  private int runNumber;
  private final String[] gainNames={"kP","kI","kD","kS","kV","kA","kG"};

  protected Lab(String root,List<Profile> profiles,BooleanSupplier deadman,Subsystem requirement) {
    this.root=root; this.profiles=List.copyOf(profiles); this.deadman=deadman;
    command=new Run(requirement);
  }
  /** Call after subclass construction. */
  public final void publish() {
    num("Profile",0); num("Test",0); num("Duration",2); num("VoltageLimit",2); flag("Abort",false);
    text("Profiles",String.join(" | ",java.util.stream.IntStream.range(0,profiles.size()).mapToObj(i->i+": "+profiles.get(i).name).toList()));
    text("Tests","0=Step | 1=Ramp+ | 2=Ramp- | 3=Dynamic+ | 4=Dynamic- | 5=Perfil");
    text("Status","IDLE"); text("Diagnosis","Selecione perfil e teste; segure LB+RB; execute Run em TEST.");
    text("NextCandidate","Sem sugestao"); text("ChannelAnalysis","Sem dados"); text("Fit","Sem dados"); text("Best","Sem testes comparaveis"); text("History","Nenhum teste"); text("Export","Sem candidato");
    flag("Running",false); flag("Allowed",false); flag("FitValid",false); flag("MetricsValid",false);
    for(String k:new String[]{"Setpoint","Measurement","Error","Voltage","RequestedVoltage","Current","RiseTime","SettlingTime","Overshoot","RMSE","FinalError","Saturation","Score","Elapsed","Channel0","Channel1","Channel2","Channel3","FitKS","FitKV","FitKA","FitKG","FitR2"}) num(k,0);
    load(0); SmartDashboard.putData(root+"/Run",edu.wpi.first.wpilibj2.command.Commands.runOnce(() -> {
      if (allowed() && !command.isScheduled()) command.schedule();
      else if (!command.isScheduled()) text("Status", "Bloqueado: habilite TEST e segure LB+RB.");
    }).ignoringDisable(true));
    SmartDashboard.putData(root+"/LoadSuggestion",edu.wpi.first.wpilibj2.command.Commands.runOnce(this::loadSuggestion).ignoringDisable(true));
  }
  private void load(int i) {
    selected=i; Profile p=profiles.get(i); Gains g=p.defaults;
    writeGains(g); suggestion=null; text("NextCandidate","Sem sugestao deste perfil");
    num("Target",p.defaultStep); num("VoltageLimit",Math.min(2,p.maxVoltage));
    text("SelectedProfile",p.name+" | "+p.unit+(p.position?" (degrau relativo de posicao)":"/s"));
    text("Units", "PID em "+p.unit+(p.position?" de erro":"/s de erro")+"; FF em V, "+p.unit+"/s, "+p.unit+"/s²");
    text("Fit","Execute testes deste perfil"); flag("FitValid",false); flag("MetricsValid",false); text("Best","Selecione e execute um teste comparavel"); text("Export","Sem candidato deste perfil");
  }
  private void writeGains(Gains g){double[] a={g.p(),g.i(),g.d(),g.s(),g.v(),g.a(),g.g()};for(int j=0;j<a.length;j++)num(gainNames[j],a[j]);}
  private void loadSuggestion(){if(!command.isScheduled()&&suggestion!=null&&suggestionProfile==selected&&index(get("Profile"),profiles.size())==selected){writeGains(suggestion);text("NextCandidate","Carregado nos campos; execute novo teste manualmente.");}}
  protected String configurationKey(){return "default";}
  public final void periodic() {
    flag("Allowed",allowed());
    if(!command.isScheduled()) {
      int i=index(get("Profile"),profiles.size()); if(i>=0&&i!=selected) load(i);
    }
  }
  public final void cancel() { command.cancel(); }
  protected abstract boolean platformAllowed();
  protected abstract void begin(Profile p,int index);
  /** Prepare the plant before timing. Returns true once ready. */
  protected abstract boolean prepare(double dt);
  protected abstract Reading[] read();
  /** Applies volts, and advances simulation if applicable. */
  protected abstract void apply(double[] volts,double dt);
  protected abstract String fault(Profile p,Reading[] readings);
  protected abstract void stop();
  protected String channelName(int channel) { return "M"+channel; }
  private boolean allowed() { return DriverStation.isTestEnabled()&&!DriverStation.isFMSAttached()&&deadman.getAsBoolean()&&platformAllowed(); }
  protected final void num(String k,double v){ SmartDashboard.putNumber(root+"/"+k,v); }
  protected final void text(String k,String v){ SmartDashboard.putString(root+"/"+k,v); }
  protected final void flag(String k,boolean v){ SmartDashboard.putBoolean(root+"/"+k,v); }
  private double get(String k){ return SmartDashboard.getNumber(root+"/"+k,Double.NaN); }
  private static int index(double v,int n){return Double.isFinite(v)&&v>=0&&v<n&&v==Math.rint(v)?(int)v:-1;}
  private static boolean between(double v,double lo,double hi){return Double.isFinite(v)&&v>=lo&&v<=hi;}
  private static boolean feedbackTest(Test t){return t==Test.STEP||t==Test.PROFILE;}
  private final class Run extends Command {
    private Profile p; private int profileIndex; private Test test; private Gains gains;
    private double target, limit, duration, start, previous, testStart;
    private boolean done, success, prepared, started;
    private String reason;
    private double[] initial, goals;
    private Controller[] controllers;
    private List<List<Sample>> samples;
    Run(Subsystem requirement){addRequirements(requirement);setName(root+" Run");}
    @Override public void initialize(){
      done=success=prepared=started=false; reason=""; samples=new ArrayList<>();
      flag("Running",false); flag("MetricsValid",false); suggestion=null; text("NextCandidate","Teste em andamento ou aguardando resultado");
      for(int i=0;i<4;i++)num("Channel"+i,0);
      if(!allowed()){reject("Bloqueado: TEST, LB+RB, controle neutro, plataforma e seguranca.");return;}
      if(SmartDashboard.getBoolean(root+"/Abort",false)){reject("Desative Abort antes de iniciar.");return;}
      profileIndex=index(get("Profile"),profiles.size()); int t=index(get("Test"),Test.values().length);
      if(profileIndex<0||t<0||profileIndex!=selected){reject("Perfil/teste invalido ou ainda nao carregado.");return;}
      p=profiles.get(profileIndex); test=Test.values()[t];
      gains=new Gains(get("kP"),get("kI"),get("kD"),get("kS"),get("kV"),get("kA"),get("kG"));
      target=get("Target"); limit=get("VoltageLimit"); duration=get("Duration");
      if(!gains.valid()||!between(limit,.25,p.maxVoltage)||!between(duration,.5,4)||
          (feedbackTest(test)&&(!between(Math.abs(target),.01,p.maxStep)))){reject("Parametros invalidos: confira ganhos, alvo, tensao e duracao.");return;}
      if(p.gravity==Gravity.NONE&&gains.g()!=0){reject("kG deve ser zero neste perfil.");return;}
      started=true; try { begin(p,profileIndex); } catch(RuntimeException ex){reject("Falha ao preparar: "+ex.getMessage());return;} start=previous=Timer.getFPGATimestamp();
      flag("Running",true); text("Status","PREPARANDO"); text("Diagnosis","Preparando mecanismo; parametros congelados para este teste.");
      Logger.recordOutput(root+"/ActiveGains",gains.text());
    }
    @Override public void execute(){
      if(done)return;
      double now=Timer.getFPGATimestamp(),dt=now-previous; previous=now;
      if(!allowed()||SmartDashboard.getBoolean(root+"/Abort",false)){reject("Abortado: autorizacao, modo, seguranca ou Abort.");return;}
      if(dt>=0&&dt<.001){previous-=dt;return;}
      if(!between(dt,.001,.08)){reject("Abortado: intervalo de controle invalido.");return;}
      Reading[] readings=read();
      if(readings.length==0||Arrays.stream(readings).anyMatch(r->!r.valid())){reject("Leitura invalida.");return;}
      String problem=fault(p,readings); if(problem!=null){reject(problem);return;}
      if(!prepared){
        if(now-start>2){reject("Timeout de preparacao/alinhamento.");return;}
        if(!prepare(dt))return;
        readings=read(); initial=new double[readings.length]; goals=new double[readings.length]; controllers=new Controller[readings.length];
        for(int i=0;i<readings.length;i++){
          initial[i]=p.position?readings[i].position():readings[i].velocity(); goals[i]=initial[i]+target;
          if(!p.position) goals[i]=target;
          controllers[i]=new Controller(); samples.add(new ArrayList<>());
        }
        prepared=true; testStart=now; text("Status","EXECUTANDO");
      }
      double elapsed=now-testStart;
      if(elapsed>=duration){success=true;done=true;stop();return;}
      double[] out=new double[readings.length]; double[] measurements=new double[readings.length],references=new double[readings.length];
      for(int i=0;i<readings.length;i++){
        Reading r=readings[i]; double measured=p.position?r.position():r.velocity();
        if(p.circular) measured=initial[i]+SctMath.wrapRot(measured-initial[i]);
        measurements[i]=measured;
        references[i]=goals[i];
        if(test==Test.STEP) out[i]=controllers[i].calculate(gains,goals[i],measured,p.position?0:goals[i],0,r.position(),p.gravity,dt,limit,p.circular);
        else if(test==Test.PROFILE){
          Reference ref=SctMath.smoothReference(initial[i],goals[i],elapsed,duration*.65);references[i]=ref.value();
          out[i]=controllers[i].calculate(gains,ref.value(),measured,p.position?ref.rate():ref.value(),p.position?ref.acceleration():ref.rate(),r.position(),p.gravity,dt,limit,p.circular);
        }
        else { double sign=(test==Test.RAMP_REVERSE||test==Test.DYNAMIC_REVERSE)?-1:1;
          out[i]=sign*limit*((test==Test.RAMP_FORWARD||test==Test.RAMP_REVERSE)?Math.min(1,elapsed/duration):1); }
        if(!Double.isFinite(out[i])){reject("Saida invalida.");return;}
        samples.get(i).add(new Sample(elapsed,references[i],measured,r,out[i]));
        num("Channel"+i,measured);
      }
      Reading r=readings[0]; double displayedTarget=feedbackTest(test)?references[0]:0;
      num("Setpoint",displayedTarget); num("Measurement",measurements[0]); num("Error",feedbackTest(test)?displayedTarget-measurements[0]:0);
      num("Voltage",r.voltage()); num("RequestedVoltage",out[0]); num("Current",r.current()); num("Elapsed",elapsed);
      Logger.recordOutput(root+"/Setpoint",displayedTarget); Logger.recordOutput(root+"/Measurements",measurements);
      Logger.recordOutput(root+"/RequestedVolts",out); Logger.recordOutput(root+"/AppliedVolts",Arrays.stream(readings).mapToDouble(Reading::voltage).toArray());
      Logger.recordOutput(root+"/Current",Arrays.stream(readings).mapToDouble(Reading::current).toArray());
      Logger.recordOutput(root+"/Position",Arrays.stream(readings).mapToDouble(Reading::position).toArray());
      Logger.recordOutput(root+"/Velocity",Arrays.stream(readings).mapToDouble(Reading::velocity).toArray());
      try { apply(out,dt); } catch (RuntimeException ex) { reject("Saida interrompida: "+ex.getMessage()); }
    }
    private void reject(String message){reason=message;done=true;if(started)stop();}
    @Override public boolean isFinished(){return done;}
    @Override public void end(boolean interrupted){
      if(started)stop(); flag("Running",false); num("RequestedVoltage",0);
      if(interrupted||!success){text("Status","ABORTADO");text("Diagnosis",interrupted?"Interrompido pelo scheduler/mudanca de modo.":reason);Logger.recordOutput(root+"/Result",interrupted?"Interrupted":reason);return;}
      runNumber++; text("Status","CONCLUIDO");
      if(samples.isEmpty()||samples.get(0).size()<10){text("Diagnosis","Poucas amostras; resultado descartado.");return;}
      if(feedbackTest(test)) finishStep(); else finishFit();
    }
    private void finishStep(){
      Metrics worst=null; double worstStep=target; StringBuilder detail=new StringBuilder();
      for(int i=0;i<samples.size();i++){
        Metrics m=test==Test.PROFILE?SctMath.analyzeTracking(samples.get(i),limit,duration*.65):SctMath.analyze(samples.get(i),limit); double step=goals[i]-initial[i];
        detail.append(channelName(i)).append(String.format(Locale.ROOT,": RMS %.4f, score %.1f | ",m.rms(),m.score()));
        if(worst==null||m.score()<worst.score()){worst=m;worstStep=step;}
      }
      Metrics m=worst; flag("MetricsValid",true); num("RiseTime",finiteOrMinusOne(m.rise()));num("SettlingTime",finiteOrMinusOne(m.settling()));num("Overshoot",m.overshoot());num("RMSE",m.rms());num("FinalError",m.finalError());num("Saturation",m.saturation());num("Score",m.score());
      String advice=test==Test.PROFILE?(m.saturation()>20?"Perfil saturado: aumente a duracao/reduza alvo; nao force ganhos.":"Perfil: avalie RMSE e FF kV/kA; compare com mesmo perfil e carga."):SctMath.diagnosis(m,worstStep); text("Diagnosis",advice); text("ChannelAnalysis",detail.toString());
      String key=profileIndex+":"+test+":"+configurationKey()+":"+target+":"+limit+":"+duration+":"+Arrays.toString(Arrays.stream(initial).map(x->Math.rint(x*20)/20).toArray());
      if(m.score()>best.getOrDefault(key,-1.0)){best.put(key,m.score());bestDetails.put(key,String.format(Locale.ROOT,"Melhor deste grupo %.1f/100 | %s",m.score(),gains.text()));}
      text("Best",bestDetails.get(key));
      suggestion=test==Test.STEP?SctMath.nextCandidate(gains,m,worstStep):null;suggestionProfile=profileIndex;
      text("NextCandidate",suggestion==null?"Sem ajuste automatico seguro; valide FF/mecanica e outras condicoes.":"Sugestao (uma constante, nao aplicada): "+suggestion.text());
      text("Export","CANDIDATO experimental (nao aplicado): "+gains.text());
      String result="Teste "+runNumber+" | "+p.name+" | "+test+" | "+gains.text()+" | "+detail;
      history(result);Logger.recordOutput(root+"/Score",m.score());Logger.recordOutput(root+"/Result",result);Logger.recordOutput(root+"/Diagnosis",advice);
    }
    private void finishFit(){
      StringBuilder report=new StringBuilder(); boolean all=true; Fit first=null;
      for(int i=0;i<samples.size();i++){
        String key=profileIndex+":"+configurationKey()+":"+i; List<List<Sample>> group=traces.computeIfAbsent(key,k->new ArrayList<>());
        group.add(List.copyOf(samples.get(i))); if(group.size()>16)group.remove(0);
        Fit f=SctMath.fit(group,p.gravity); if(i==0)first=f; all&=f.valid();report.append(channelName(i)).append(": ").append(f.text()).append(" | ");
      }
      flag("FitValid",all);suggestion=null;text("NextCandidate","Sem sugestao ate obter ajuste valido");text("Fit",report.toString());text("Diagnosis",all?"FF candidato; validar em novos testes. Nenhuma constante aplicada.":"Complete rampas/degraus nos dois sentidos e confira limites.");
      if(first!=null&&all){
        if(samples.size()==1){suggestion=new Gains(gains.p(),gains.i(),gains.d(),first.kS(),first.kV(),first.kA(),first.kG());if(!suggestion.valid())suggestion=null;suggestionProfile=profileIndex;text("NextCandidate",suggestion==null?"FF fora dos limites do SCT":"FF candidato: "+suggestion.text());}
        else {suggestion=null;text("NextCandidate","Drive: compare os quatro ajustes; nao carregar automaticamente um unico modulo.");}
        num("FitKS",first.kS());num("FitKV",first.kV());num("FitKA",first.kA());num("FitKG",first.kG());num("FitR2",first.r2());text("Export",report.toString());}
      history("Teste "+runNumber+" | "+p.name+" | "+test+" | "+report); Logger.recordOutput(root+"/Result",report.toString());
    }
    private double finiteOrMinusOne(double v){return Double.isFinite(v)?v:-1;}
  }
  private final Deque<String> history=new ArrayDeque<>();
  private void history(String item){history.addFirst(item);while(history.size()>12)history.removeLast();text("History",String.join("\n",history));}
}
