package frc.robot.sharks.sct.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Pure math: no WPILib, CAN, NetworkTables or hardware side effects. */
public final class SctMath {
  private SctMath() {}
  public enum Gravity { NONE, CONSTANT, COSINE }
  public record Gains(double p, double i, double d, double s, double v, double a, double g) {
    public boolean valid() {
      for (double x : new double[]{p,i,d,s,v,a,g}) if (!Double.isFinite(x) || x < 0 || x > 100) return false;
      return true;
    }
    public String text() { return String.format(Locale.ROOT,"kP=%.5f kI=%.5f kD=%.5f kS=%.5f kV=%.5f kA=%.5f kG=%.5f",p,i,d,s,v,a,g); }
  }
  /** Position and velocity use the same coordinate units: rotations or meters. */
  public record Reading(double position, double velocity, double voltage, double current) {
    public boolean valid() { return Double.isFinite(position) && Double.isFinite(velocity) && Double.isFinite(voltage) && Double.isFinite(current); }
  }
  public record Sample(double time, double target, double measurement, Reading reading, double request) {}
  public record Metrics(double rise, double settling, double overshoot, double finalError,
                        double rms, double saturation, int crossings, double score) {}
  public record Fit(boolean valid, String reason, double kS, double kV, double kA, double kG, double rmse, double r2, int samples) {
    public String text() { return valid ? String.format(Locale.ROOT,"Candidato FF: kS=%.5f kV=%.5f kA=%.5f kG=%.5f | RMSE %.3f V | R2 %.3f | n=%d",kS,kV,kA,kG,rmse,r2,samples) : reason; }
  }
  public static double clamp(double x,double min,double max) { return Math.max(min,Math.min(max,x)); }
  public static double wrapRot(double x) { return x-Math.floor(x+0.5); }
  public static double gravity(Gravity type,double position) {
    return switch(type) { case NONE -> 0; case CONSTANT -> 1; case COSINE -> Math.cos(2*Math.PI*position); };
  }
  /** Derivative on measurement and conditional integration. Output always bounded. */
  public static final class Controller {
    private double integral, previous;
    private boolean first=true;
    public double calculate(Gains g, double target, double measurement, double targetVelocity,
                            double targetAcceleration, double position, Gravity gravity,
                            double dt,double limit,boolean circular) {
      double error=target-measurement;
      if(circular) error=wrapRot(error);
      double delta=measurement-previous;
      if(circular) delta=wrapRot(delta);
      double derivative=first?0:delta/dt;
      first=false; previous=measurement;
      double sign=Math.signum(Math.abs(targetVelocity)>1e-6?targetVelocity:error);
      double ff=g.s*sign+g.v*targetVelocity+g.a*targetAcceleration+g.g*gravity(gravity,position);
      double candidate=clamp(integral+error*dt,-100,100);
      double raw=ff+g.p*error+g.i*candidate-g.d*derivative;
      if(Math.abs(raw)<=limit || Math.signum(error)!=Math.signum(raw)) integral=candidate;
      return clamp(ff+g.p*error+g.i*integral-g.d*derivative,-limit,limit);
    }
  }
  public static Metrics analyze(List<Sample> samples,double voltageLimit) {
    if(samples.size()<3) throw new IllegalArgumentException("Poucas amostras");
    double initial=samples.get(0).measurement, target=samples.get(0).target, delta=target-initial;
    double scale=Math.max(Math.abs(delta),1e-3), tolerance=Math.max(scale*.02,0.005);
    double t0=samples.get(0).time, t10=Double.NaN,t90=Double.NaN,over=0,sum=0,tail=0;
    int outside=-1,sat=0,tailCount=0,crossings=0,lastSign=0;
    double duration=samples.get(samples.size()-1).time-t0;
    for(int j=0;j<samples.size();j++) {
      Sample s=samples.get(j); double e=target-s.measurement;
      double progress=(s.measurement-initial)*Math.signum(delta)/scale;
      if(progress>=.1 && Double.isNaN(t10)) t10=s.time;
      if(progress>=.9 && Double.isNaN(t90)) t90=s.time;
      over=Math.max(over,100*(progress-1)); sum+=e*e;
      if(Math.abs(e)>tolerance) { outside=j; int sign=(int)Math.signum(e); if(lastSign!=0&&sign!=lastSign) crossings++; lastSign=sign; }
      if(Math.abs(s.request)>=voltageLimit*.98 || Math.abs(s.reading.voltage)>=voltageLimit*.98) sat++;
      if(s.time-t0>=Math.max(0,duration-.5)) { tail+=Math.abs(e); tailCount++; }
    }
    double settling=outside>=samples.size()-1?Double.NaN:samples.get(outside+1).time-t0;
    // Require at least 0.3s of observed stable behavior, not a single last sample.
    if(Double.isFinite(settling)&&duration-settling<.3) settling=Double.NaN;
    double rms=Math.sqrt(sum/samples.size()), finalError=tail/Math.max(1,tailCount), saturation=100.0*sat/samples.size();
    double score=clamp(100-35*rms/scale-20*finalError/scale-.8*over-.2*saturation-(Double.isFinite(settling)?Math.min(20,4*settling):20),0,100);
    return new Metrics(t90-t10,settling,over,finalError,rms,saturation,crossings,score);
  }
  /** Quintic reference with zero velocity/acceleration at the start and end. */
  public record Reference(double value,double rate,double acceleration) {}
  public static Reference smoothReference(double initial,double goal,double t,double motionTime){
    double u=clamp(t/motionTime,0,1),d=goal-initial;
    double f=u*u*u*(10+u*(-15+6*u));
    double fp=30*u*u*(1-u)*(1-u),fpp=60*u*(1-u)*(1-2*u);
    return new Reference(initial+d*f,d*fp/motionTime,d*fpp/(motionTime*motionTime));
  }
  /** Tracking error versus instantaneous reference. Rise time is not a step-response metric here. */
  public static Metrics analyzeTracking(List<Sample> samples,double voltageLimit,double motionTime){
    if(samples.size()<3)throw new IllegalArgumentException("Poucas amostras");
    double start=samples.get(0).measurement,goal=samples.get(samples.size()-1).target,delta=goal-start;
    double scale=Math.max(.005,Math.abs(delta)),tol=Math.max(.005,.02*scale),sum=0,tail=0,over=0;
    int sat=0,last=-1,tailCount=0;double end=samples.get(samples.size()-1).time;
    for(int j=0;j<samples.size();j++){
      Sample s=samples.get(j);double e=s.target-s.measurement;sum+=e*e;
      if(Math.abs(s.request)>=voltageLimit*.98||Math.abs(s.reading.voltage)>=voltageLimit*.98)sat++;
      if(s.time>=motionTime){if(Math.abs(e)>tol)last=j;over=Math.max(over,100*((s.measurement-start)*Math.signum(delta)/scale-1));}
      if(s.time>=end-.5){tail+=Math.abs(e);tailCount++;}
    }
    double settle=last==samples.size()-1?Double.NaN:last<0?motionTime:samples.get(last+1).time;
    if(Double.isFinite(settle)&&end-settle<.3)settle=Double.NaN;
    double rms=Math.sqrt(sum/samples.size()),finalError=tail/Math.max(1,tailCount),saturation=100.0*sat/samples.size();
    double score=clamp(100-35*rms/scale-20*finalError/scale-.8*over-.2*saturation-(Double.isFinite(settle)?Math.min(20,4*Math.max(0,settle-motionTime)):20),0,100);
    return new Metrics(Double.NaN,Double.isFinite(settle)?Math.max(0,settle-motionTime):Double.NaN,over,finalError,rms,saturation,0,score);
  }
  public static String diagnosis(Metrics m,double step) {
    if(m.saturation>20) return "Saturacao: reduza demanda; verifique bateria, atrito e limite de tensao antes do PID.";
    if(m.crossings>=3) return "Oscilacao: investigue folgas, atraso e ruido; reduza kP/kI ou avalie amortecimento kD.";
    if(m.overshoot>10) return "Overshoot: teste reduzir kP/kI; avalie kD com cautela e repita.";
    if(m.finalError>Math.max(.005,.02*Math.abs(step))) return "Erro final: valide kS/kV/kG; depois avalie kP ou pequeno kI.";
    if(!Double.isFinite(m.settling)||m.settling>2) return "Resposta lenta: verifique perfil/limites; teste incremento pequeno de kP.";
    return "Resposta candidata: valide em outros setpoints, sentidos e cargas.";
  }
  /** Conservative coordinate-search proposal, never automatically actuates hardware. */
  public static Gains nextCandidate(Gains g,Metrics m,double step){
    if(m.saturation>20)return null;
    if(m.crossings>=3||m.overshoot>10){
      if(g.i>0)return new Gains(g.p,g.i*.9,g.d,g.s,g.v,g.a,g.g);
      if(g.p>0)return new Gains(g.p*.9,g.i,g.d,g.s,g.v,g.a,g.g);
      return null;
    }
    if(m.finalError>Math.max(.005,.02*Math.abs(step)))return null; // identify feedforward first
    if(!Double.isFinite(m.settling)||m.settling>2){double p=Math.min(100,Math.max(.01,g.p*1.1));return p==g.p?null:new Gains(p,g.i,g.d,g.s,g.v,g.a,g.g);}
    return null;
  }
  /** Least squares on voltage = kS sign(v) + kV v + kA a + kG f(position).
   * Each trace is independent; no differentiation across test boundaries. */
  public static Fit fit(List<List<Sample>> traces,Gravity gravity) {
    int n=gravity==Gravity.NONE?3:4; List<double[]> rows=new ArrayList<>(); List<Double> ys=new ArrayList<>();
    boolean pos=false,neg=false;
    for(List<Sample> trace:traces) for(int j=2;j<trace.size()-2;j++) {
      Sample s=trace.get(j), l=trace.get(j-2), r=trace.get(j+2); double dt=r.time-l.time;
      double v=s.reading.velocity, a=(r.reading.velocity-l.reading.velocity)/dt;
      if(dt<.025||dt>.25||Math.abs(v)<.015||!Double.isFinite(a)||!s.reading.valid()) continue;
      pos|=v>0; neg|=v<0;
      double[] x={Math.signum(v),v,a,gravity(gravity,s.reading.position)};
      rows.add(x); ys.add(s.reading.voltage);
    }
    if(rows.size()<30||!pos||!neg) return invalid("Execute rampas e degraus nos dois sentidos; dados insuficientes.",rows.size());
    double[] norm=new double[n];
    for(double[] x:rows) for(int k=0;k<n;k++) norm[k]+=x[k]*x[k];
    for(int k=0;k<n;k++) { norm[k]=Math.sqrt(norm[k]); if(norm[k]<1e-8) return invalid("Excitacao insuficiente.",rows.size()); }
    double[][] matrix=new double[n][n+1];
    for(int j=0;j<rows.size();j++) for(int k=0;k<n;k++) {
      double x=rows.get(j)[k]/norm[k]; for(int h=0;h<n;h++) matrix[k][h]+=x*rows.get(j)[h]/norm[h]; matrix[k][n]+=x*ys.get(j);
    }
    for(int k=0;k<n;k++) {
      int pivot=k; for(int j=k+1;j<n;j++) if(Math.abs(matrix[j][k])>Math.abs(matrix[pivot][k])) pivot=j;
      double[] tmp=matrix[k]; matrix[k]=matrix[pivot]; matrix[pivot]=tmp;
      double d=matrix[k][k]; if(Math.abs(d)<1e-5) return invalid("Regressao mal condicionada; varie velocidade, aceleracao e posicao.",rows.size());
      for(int h=k;h<=n;h++) matrix[k][h]/=d;
      for(int j=0;j<n;j++) if(j!=k) { double f=matrix[j][k]; for(int h=k;h<=n;h++) matrix[j][h]-=f*matrix[k][h]; }
    }
    double[] beta=new double[4]; for(int k=0;k<n;k++) beta[k]=matrix[k][n]/norm[k];
    double mean=ys.stream().mapToDouble(Double::doubleValue).average().orElse(0),sse=0,sst=0;
    for(int j=0;j<rows.size();j++) { double predicted=0; for(int k=0;k<n;k++) predicted+=rows.get(j)[k]*beta[k]; sse+=Math.pow(ys.get(j)-predicted,2); sst+=Math.pow(ys.get(j)-mean,2); }
    double rmse=Math.sqrt(sse/rows.size()),r2=sst>1e-9?1-sse/sst:0;
    for(double b:beta) if(!Double.isFinite(b)||b< -0.02) return invalid("Coeficiente negativo/invalido; revise sinais e dados.",rows.size());
    if(r2<.80||rmse>.75) return invalid("Ajuste fraco; R2="+r2+" RMSE="+rmse,rows.size());
    return new Fit(true,"Validar em teste independente",Math.max(0,beta[0]),Math.max(0,beta[1]),Math.max(0,beta[2]),Math.max(0,beta[3]),rmse,r2,rows.size());
  }
  private static Fit invalid(String why,int count) { return new Fit(false,why,0,0,0,0,Double.NaN,Double.NaN,count); }
}
