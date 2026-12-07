package frc.robot.sharks.sct;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.generated.TunerConstants;
import frc.robot.sharks.Constants;
import frc.robot.sharks.sct.swerve.SwerveLab;
import frc.robot.sharks.sct.compact.CompactSysId;
import frc.robot.sharks.sct.mechanisms.MechanismLab;
import frc.robot.sharks.sct.core.SctMath.Reading;
import frc.robot.sharks.subsystems.swerve.Drive;
import edu.wpi.first.wpilibj2.command.Commands;
import java.nio.file.Files;
import java.util.Locale;
import java.util.function.BooleanSupplier;
import java.util.regex.Pattern;

/** Public entry point for the two independent labs. No competition gain is overwritten. */
public final class SCT {
  private final SwerveLab swerve;
  private final CompactSysId compact;
  private final MechanismLab mechanisms;
  private final Drive drive;
  private double[] radiusStart;
  public SCT(Drive drive,BooleanSupplier deadman){
    this.drive=drive;swerve=new SwerveLab(drive,deadman);mechanisms=new MechanismLab(drive,deadman,drive::sctStop);compact=new CompactSysId(drive);
    SmartDashboard.putBoolean("SCT/RealEnabled",Constants.Seguranca.SCT_REAL_HABILITADO);
    SmartDashboard.putString("SCT/Platform",Constants.MODO_ATUAL.name());
    audit();
    SmartDashboard.putNumber("SCT/Physical/MeasuredDistanceM",2);
    SmartDashboard.putString("SCT/Physical/RadiusResult","Desabilitado: marque inicio, empurre em linha reta e meca distancia externa.");
    SmartDashboard.putData("SCT/Physical/MarkStart",Commands.runOnce(this::markStart).ignoringDisable(true));
    SmartDashboard.putData("SCT/Physical/CalculateRadius",Commands.runOnce(this::calculateRadius).ignoringDisable(true));
  }
  public void periodic(){swerve.periodic();mechanisms.periodic();compact.periodic();if(!DriverStation.isDisabled())radiusStart=null;}
  public void cancel(){swerve.cancel();mechanisms.cancel();compact.cancel();}
  private void audit(){
    try {
      String json=Files.readString(Filesystem.getDeployDirectory().toPath().resolve("pathplanner/settings.json"));
      double mass=number(json,"robotMass"),moi=number(json,"robotMOI"),radius=number(json,"driveWheelRadius"),gear=number(json,"driveGearing"),cof=number(json,"wheelCOF");
      var c=TunerConstants.FrontLeft;
      String result=String.format(Locale.ROOT,"Java / PathPlanner: massa %.3f / %.3f kg | MOI %.3f / %.3f | raio %.4f / %.4f m | reducao %.3f / %.3f | COF %.3f / %.3f",Constants.Swerve.MASSA_COM_BATERIA_E_BUMPERS_KG,mass,Constants.Swerve.MOMENTO_INERCIA_ESTIMADO_KG_M2,moi,c.WheelRadius,radius,c.DriveMotorGearRatio,gear,Constants.Autonomo.COEFICIENTE_ATRITO_RODA,cof);
      boolean mismatch=Math.abs(mass-Constants.Swerve.MASSA_COM_BATERIA_E_BUMPERS_KG)>.1||Math.abs(moi-Constants.Swerve.MOMENTO_INERCIA_ESTIMADO_KG_M2)>.05||Math.abs(radius-c.WheelRadius)>.0001||Math.abs(gear-c.DriveMotorGearRatio)>.01||Math.abs(cof-Constants.Autonomo.COEFICIENTE_ATRITO_RODA)>.01;
      SmartDashboard.putString("SCT/Physical/Audit",result);SmartDashboard.putBoolean("SCT/Physical/Mismatch",mismatch);
      SmartDashboard.putString("SCT/Physical/Recommendation",mismatch?"Divergencia: confira medicoes reais; nenhum valor alterado.":"Configuracoes coerentes; ainda precisam ser validadas.");
    } catch(Exception ex){SmartDashboard.putString("SCT/Physical/Audit","Falha ao ler PathPlanner: "+ex.getMessage());SmartDashboard.putBoolean("SCT/Physical/Mismatch",true);}
  }
  private static double number(String json,String key){var m=Pattern.compile("\""+key+"\"\\s*:\\s*([-+0-9.eE]+)").matcher(json);if(!m.find())throw new IllegalArgumentException(key);double x=Double.parseDouble(m.group(1));if(!Double.isFinite(x))throw new IllegalArgumentException(key);return x;}
  private boolean passiveAllowed(){return DriverStation.isDisabled()&&!DriverStation.isFMSAttached()&&Constants.MODO_ATUAL==Constants.Mode.REAL&&drive.sctSensorsHealthy();}
  private boolean readingsValid(Reading[] readings,Reading[] turns){for(int i=0;i<4;i++)if(!readings[i].valid()||!turns[i].valid()||Math.abs(turns[i].position())>5.0/360||Math.abs(readings[i].velocity())>.10)return false;return true;}
  private void markStart(){
    radiusStart=null;if(!passiveAllowed()){radiusMessage("Somente REAL desabilitado, sem FMS.");return;}
    Reading[] r=drive.sctRead(false),t=drive.sctRead(true);if(!readingsValid(r,t)){radiusMessage("Alinhe as rodas manualmente e pare.");return;}
    radiusStart=java.util.Arrays.stream(r).mapToDouble(Reading::position).toArray();radiusMessage("Inicio marcado. Desloque em linha reta sem derrapar; informe distancia medida.");
  }
  private void calculateRadius(){
    if(!passiveAllowed()||radiusStart==null){radiusMessage("Marque inicio valido primeiro.");return;}
    Reading[] r=drive.sctRead(false),t=drive.sctRead(true);if(!readingsValid(r,t)){radiusMessage("Rodas desalinhadas ou em movimento.");return;}
    double distance=SmartDashboard.getNumber("SCT/Physical/MeasuredDistanceM",0);if(!Double.isFinite(distance)||distance<.5||distance>20){radiusMessage("Distancia deve estar entre 0.5 e 20 m.");return;}
    double sum=0,min=1,max=0;StringBuilder detail=new StringBuilder();double direction=0;
    for(int i=0;i<4;i++){double turns=r[i].position()-radiusStart[i];if(Math.abs(turns)<1||i>0&&Math.signum(turns)!=direction){radiusMessage("Rotacoes insuficientes ou sinais inconsistentes.");return;}direction=Math.signum(turns);double rad=distance/(2*Math.PI*Math.abs(turns));if(rad<.02||rad>.10){radiusMessage("Raio incompativel; confira distancia e reducao.");return;}sum+=rad;min=Math.min(min,rad);max=Math.max(max,rad);detail.append(String.format(Locale.ROOT,"M%d %.2f mm | ",i,rad*1000));}
    if((max-min)/(sum/4)>.08){radiusMessage("Dispersao >8%; repita sem derrapar. "+detail);return;}
    radiusMessage(String.format(Locale.ROOT,"Candidato raio %.2f mm | %s | nao aplicado",sum/4*1000,detail));radiusStart=null;
  }
  private void radiusMessage(String s){SmartDashboard.putString("SCT/Physical/RadiusResult",s);}
}
