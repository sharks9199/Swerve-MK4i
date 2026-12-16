package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class TunablePID {
  private static final String RAIZ = "TunablePID/";
  /** Intervalo minimo entre leituras da rede, para nao pesar no loop de 20 ms. */
  private static final double INTERVALO_LEITURA_S = 0.2;

  private static final double MAX_GANHO = 1000.0;
  private static final double MAX_FF = 100.0;

  private final String nome;
  private boolean publicado = false;
  private double ultimaLeitura = Double.NEGATIVE_INFINITY;
  private int versao = 0;

  private double kP;
  private double kI;
  private double kD;
  private double kS;
  private double kV;
  private double kA;
  private double kG;

  /** PID simples (feedforward zerado). */
  public TunablePID(String nome, double kP, double kI, double kD) {
    this(nome, kP, kI, kD, 0.0, 0.0, 0.0, 0.0);
  }

  /** PID com feedforward (kS, kV, kA) e gravidade (kG). */
  public TunablePID(
      String nome,
      double kP,
      double kI,
      double kD,
      double kS,
      double kV,
      double kA,
      double kG) {
    this.nome = nome;
    this.kP = kP;
    this.kI = kI;
    this.kD = kD;
    this.kS = kS;
    this.kV = kV;
    this.kA = kA;
    this.kG = kG;
  }

  public String nome() {
    return nome;
  }

  public double kP() {
    return kP;
  }

  public double kI() {
    return kI;
  }

  public double kD() {
    return kD;
  }

  public double kS() {
    return kS;
  }

  public double kV() {
    return kV;
  }

  public double kA() {
    return kA;
  }

  public double kG() {
    return kG;
  }

  /** Incrementa a cada mudanca aceita; usado pelo {@link Tracker}. */
  public int versao() {
    return versao;
  }

  /** Cria um PIDController do WPILib ja com os ganhos atuais. */
  public PIDController novoPIDController() {
    return new PIDController(kP, kI, kD);
  }

  /** Aplica kP/kI/kD atuais a um PIDController existente. */
  public void applyTo(PIDController controller) {
    controller.setPID(kP, kI, kD);
  }

  /**
   * Le o dashboard (no maximo a cada 200 ms) e atualiza os ganhos. Retorna {@code true} se algum
   * valor mudou nesta leitura. Prefira {@link #tracker()}, que funciona com varios consumidores.
   */
  public boolean refresh() {
    if (!TunablePIDConstants.TUNING_HABILITADO) {
      return false;
    }
    publicarSeNecessario();
    double agora = System.nanoTime() * 1e-9;
    if (agora - ultimaLeitura < INTERVALO_LEITURA_S) {
      return false;
    }
    ultimaLeitura = agora;

    double nP = ler("kP", kP, 0.0, MAX_GANHO);
    double nI = ler("kI", kI, 0.0, MAX_GANHO);
    double nD = ler("kD", kD, 0.0, MAX_GANHO);
    double nS = ler("kS", kS, -MAX_FF, MAX_FF);
    double nV = ler("kV", kV, -MAX_FF, MAX_FF);
    double nA = ler("kA", kA, -MAX_FF, MAX_FF);
    double nG = ler("kG", kG, -MAX_FF, MAX_FF);

    boolean mudou =
        nP != kP || nI != kI || nD != kD || nS != kS || nV != kV || nA != kA || nG != kG;
    if (mudou) {
      kP = nP;
      kI = nI;
      kD = nD;
      kS = nS;
      kV = nV;
      kA = nA;
      kG = nG;
      versao++;
    }
    return mudou;
  }

  /** Consumidor independente: cada instancia enxerga cada mudanca exatamente uma vez. */
  public Tracker tracker() {
    return new Tracker();
  }

  /** Acompanha mudancas de um {@link TunablePID} para um consumidor especifico. */
  public final class Tracker {
    private int vista = versao;

    private Tracker() {}

    /** {@code true} uma unica vez para cada mudanca de ganho desde a ultima chamada. */
    public boolean changed() {
      refresh();
      if (vista != versao) {
        vista = versao;
        return true;
      }
      return false;
    }
  }

  private void publicarSeNecessario() {
    if (publicado) {
      return;
    }
    publicado = true;
    SmartDashboard.setDefaultNumber(chave("kP"), kP);
    SmartDashboard.setDefaultNumber(chave("kI"), kI);
    SmartDashboard.setDefaultNumber(chave("kD"), kD);
    SmartDashboard.setDefaultNumber(chave("kS"), kS);
    SmartDashboard.setDefaultNumber(chave("kV"), kV);
    SmartDashboard.setDefaultNumber(chave("kA"), kA);
    SmartDashboard.setDefaultNumber(chave("kG"), kG);
  }

  private double ler(String ganho, double atual, double min, double max) {
    double valor = SmartDashboard.getNumber(chave(ganho), atual);
    return Double.isFinite(valor) ? MathUtil.clamp(valor, min, max) : atual;
  }

  private String chave(String ganho) {
    return RAIZ + nome + "/" + ganho;
  }
}
