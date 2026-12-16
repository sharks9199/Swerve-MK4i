
package frc.robot.sharks.commands.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.LimelightHelpers;
import frc.robot.TunablePID;
import frc.robot.TunablePIDConstants;
import frc.robot.sharks.Constants;
import frc.robot.sharks.OffsetsConstants;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.subsystems.vision.Vision;
import org.littletonrobotics.junction.Logger;

/** Rastreia e segue a gamepiece continuamente enquanto o botao RB estiver pressionado. */
public class TrackGamepiece extends Command {

    private final Drive swerve;
    private final Vision limelight;
    private final boolean finalizarAoAtingirAlvo;
    private boolean finalizado = false;

    private static final double MAX_SPEED = 3.5; // m/s (faixa 2-3 m/s)
    private static final double MAX_OMEGA = 3.5; // rad/s

    private static final double ANGLE_TOLERANCE = 1.5; // graus
    private static final double MAX_APPROACH_ANGLE = 25.0; // graus
    private static final double HISTERESE_CENTRO_GRAUS = 5.0; // evita oscilacao ao virar para o grupo
    private static final double FATOR_DESEMPATE_AREA = 1.20; // exige 20% mais area para trocar em empate

    public enum Lado {
        NENHUM("Nenhum"),
        ESQUERDA("Esquerda"),
        DIREITA("Direita");

        public final String nome;

        Lado(String nome) {
            this.nome = nome;
        }
    }

    public record AlvoSelecionado(
        double tx,
        double area,
        Lado ladoEscolhido,
        int totalDetectadas,
        int qtdEsquerda,
        int qtdDireita
    ) {} // isso aqui ele só vai gravar qual o alvo selecionado para usar depois.

    private Lado ladoAtual = Lado.NENHUM;

    private final PIDController pid = TunablePIDConstants.GAMEPIECE.novoPIDController();
    private final TunablePID.Tracker ganhos = TunablePIDConstants.GAMEPIECE.tracker();

    public TrackGamepiece(Drive swerve, Vision limelight) {
        this(swerve, limelight, false);
    }

    public TrackGamepiece(Drive swerve, Vision limelight, boolean finalizarAoAtingirAlvo) {

        this.swerve = swerve;
        this.limelight = limelight;
        this.finalizarAoAtingirAlvo = finalizarAoAtingirAlvo;

        pid.setTolerance(ANGLE_TOLERANCE);
        pid.setSetpoint(0.0);

        addRequirements(swerve, limelight);
    }

    @Override
    public void initialize() {
        finalizado = false;
        pid.reset();
        ladoAtual = Lado.NENHUM;
        swerve.stop();
        limelight.enableGamepieceTracking();
    }

    @Override
    public void execute() {
        if (ganhos.changed()) {
            TunablePIDConstants.GAMEPIECE.applyTo(pid);
        }
        turnToGamepiece();
    }

    public void turnToGamepiece() {

        if (!limelight.hasTarget()) {
            parar("Sem alvo valido");
            return;
        }

        Lado ladoAnterior = ladoAtual;
        AlvoSelecionado alvo = selecionarAlvo(
            limelight.getGamepieceDetections(),
            limelight.getTx(),
            limelight.getGamepieceArea(),
            OffsetsConstants.Limelight.TX_ALVO_GRAUS,
            ladoAtual
        );

        if (alvo == null) {
            parar("Dados invalidos");
            return;
        }

        ladoAtual = alvo.ladoEscolhido();
        if (ladoAnterior != Lado.NENHUM && ladoAnterior != ladoAtual) {
            pid.reset();
        }

        double tx = alvo.tx();
        double area = alvo.area();

        double stopArea = Constants.Vision.AREA_PARADA_GAMEPIECE_PERCENT;
        boolean aproximacaoCalibrada = Constants.Vision.APROXIMACAO_GAMEPIECE_HABILITADA
            && areaValida(stopArea);

        Logger.recordOutput("Vision/Gamepiece/AreaPercent", area);
        Logger.recordOutput("Vision/Gamepiece/StopAreaPercent", stopArea);
        Logger.recordOutput("Vision/Gamepiece/TargetTx", tx);
        Logger.recordOutput("Vision/Gamepiece/TotalDetectadas", alvo.totalDetectadas());
        Logger.recordOutput("Vision/Gamepiece/QtdEsquerda", alvo.qtdEsquerda());
        Logger.recordOutput("Vision/Gamepiece/QtdDireita", alvo.qtdDireita());
        Logger.recordOutput("Vision/Gamepiece/LadoEscolhido", alvo.ladoEscolhido().nome);
        SmartDashboard.putNumber("Gamepiece/AreaPercent", area);
        SmartDashboard.putNumber("Gamepiece/TargetTx", tx);
        SmartDashboard.putNumber("Gamepiece/TotalDetectadas", alvo.totalDetectadas());
        SmartDashboard.putNumber("Gamepiece/QtdEsquerda", alvo.qtdEsquerda());
        SmartDashboard.putNumber("Gamepiece/QtdDireita", alvo.qtdDireita());
        SmartDashboard.putString("Gamepiece/LadoEscolhido", alvo.ladoEscolhido().nome);

        if (aproximacaoCalibrada && area >= stopArea) {
            parar("Area de parada atingida (~0.5 m)");
            if (finalizarAoAtingirAlvo) {
                finalizado = true;
            }
            return;
        }

        double omega = Math.abs(tx) <= ANGLE_TOLERANCE ? 0.0
            : MathUtil.clamp(pid.calculate(tx, 0.0), -MAX_OMEGA, MAX_OMEGA);

        double alignment = MathUtil.clamp(
            1.0 - Math.abs(tx) / MAX_APPROACH_ANGLE,
            0.0,
            1.0
        );

        double vy = 0.0;
        if (aproximacaoCalibrada && Math.abs(tx) < MAX_APPROACH_ANGLE) {
            double proximidade = MathUtil.clamp(1.0 - area / stopArea, 0.0, 1.0);
            // A Limelight esta montada na lateral direita do robo (-Y no referencial WPILib).
            vy = -(MAX_SPEED * alignment * proximidade);
        }

        String estado = vy < 0.0 ? "Seguindo"
            : (aproximacaoCalibrada ? "Alinhando" : "Somente alinhamento");
        Logger.recordOutput("Vision/Gamepiece/State", estado);
        Logger.recordOutput("Vision/Gamepiece/RequestedVx", 0.0);
        Logger.recordOutput("Vision/Gamepiece/RequestedVy", vy);
        SmartDashboard.putString("Gamepiece/Estado", estado);
        SmartDashboard.putBoolean("Gamepiece/TemAlvo", true);

        if (finalizarAoAtingirAlvo && !aproximacaoCalibrada && Math.abs(tx) <= ANGLE_TOLERANCE) {
            parar("Alinhamento atingido");
            finalizado = true;
            return;
        }

        swerve.runVelocity(
            new ChassisSpeeds(0.0, vy, omega)
        );
    }

    private static boolean areaValida(double area) {
        return Double.isFinite(area) && area > 0.0 && area <= 100.0;
    }

    /**
     * Divide as bolinhas detectadas entre esquerda (tx < 0) e direita (tx >= 0),
     * escolhe o lado com maior quantidade e retorna a maior bolinha (maior area) desse lado.
     */
    static AlvoSelecionado selecionarAlvo(
        LimelightHelpers.RawDetection[] deteccoes,
        double fallbackTx,
        double fallbackArea,
        double txAlvoGraus,
        Lado ladoAnterior
    ) {
        int totalValidas = 0;
        LimelightHelpers.RawDetection unicaValida = null;

        if (deteccoes != null) {
            for (var deteccao : deteccoes) {
                if (deteccaoValida(deteccao)) {
                    totalValidas++;
                    unicaValida = deteccao;
                }
            }
        }

        if (totalValidas == 0) {
            double txRel = fallbackTx - txAlvoGraus;
            if (!Double.isFinite(txRel) || !areaValida(fallbackArea)) {
                return null;
            }
            Lado lado = txRel < 0.0 ? Lado.ESQUERDA : Lado.DIREITA;
            return new AlvoSelecionado(
                txRel,
                fallbackArea,
                lado,
                1,
                lado == Lado.ESQUERDA ? 1 : 0,
                lado == Lado.DIREITA ? 1 : 0
            );
        }

        if (totalValidas == 1) {
            double txRel = unicaValida.txnc - txAlvoGraus;
            Lado lado = txRel < 0.0 ? Lado.ESQUERDA : Lado.DIREITA;
            return new AlvoSelecionado(
                txRel,
                unicaValida.ta,
                lado,
                1,
                lado == Lado.ESQUERDA ? 1 : 0,
                lado == Lado.DIREITA ? 1 : 0
            );
        }

        int qtdEsquerda = 0;
        int qtdDireita = 0;
        double areaTotalEsquerda = 0.0;
        double areaTotalDireita = 0.0;
        double maiorAreaEsquerda = -1.0;
        double txMaiorEsquerda = 0.0;
        double maiorAreaDireita = -1.0;
        double txMaiorDireita = 0.0;

        for (var deteccao : deteccoes) {
            if (!deteccaoValida(deteccao)) {
                continue;
            }

            double txRel = deteccao.txnc - txAlvoGraus;
            if (pertenceAEsquerda(txRel, ladoAnterior)) {
                qtdEsquerda++;
                areaTotalEsquerda += deteccao.ta;
                if (melhorAlvoNoLado(deteccao.ta, txRel, maiorAreaEsquerda, txMaiorEsquerda)) {
                    maiorAreaEsquerda = deteccao.ta;
                    txMaiorEsquerda = txRel;
                }
            } else {
                qtdDireita++;
                areaTotalDireita += deteccao.ta;
                if (melhorAlvoNoLado(deteccao.ta, txRel, maiorAreaDireita, txMaiorDireita)) {
                    maiorAreaDireita = deteccao.ta;
                    txMaiorDireita = txRel;
                }
            }
        }

        Lado ladoVencedor = decidirLadoVencedor(
            qtdEsquerda,
            qtdDireita,
            areaTotalEsquerda,
            areaTotalDireita,
            ladoAnterior
        );

        double txEscolhido = ladoVencedor == Lado.ESQUERDA ? txMaiorEsquerda : txMaiorDireita;
        double areaEscolhida = ladoVencedor == Lado.ESQUERDA ? maiorAreaEsquerda : maiorAreaDireita;

        return new AlvoSelecionado(
            txEscolhido,
            areaEscolhida,
            ladoVencedor,
            totalValidas,
            qtdEsquerda,
            qtdDireita
        );
    }

    private static boolean deteccaoValida(LimelightHelpers.RawDetection deteccao) {
        return deteccao != null && Double.isFinite(deteccao.txnc) && areaValida(deteccao.ta);
    }

    private static boolean pertenceAEsquerda(double txRel, Lado ladoAnterior) {
        return switch (ladoAnterior) {
            case ESQUERDA -> txRel <= HISTERESE_CENTRO_GRAUS;
            case DIREITA -> txRel < -HISTERESE_CENTRO_GRAUS;
            case NENHUM -> txRel < 0.0;
        };
    }

    private static boolean melhorAlvoNoLado(
        double novaArea,
        double novoTx,
        double melhorAreaAtual,
        double melhorTxAtual
    ) {
        if (novaArea > melhorAreaAtual) {
            return true;
        }
        return novaArea == melhorAreaAtual && Math.abs(novoTx) < Math.abs(melhorTxAtual);
    }

    private static Lado decidirLadoVencedor(
        int qtdEsquerda,
        int qtdDireita,
        double areaTotalEsquerda,
        double areaTotalDireita,
        Lado ladoAnterior
    ) {
        if (qtdEsquerda > qtdDireita) {
            return Lado.ESQUERDA;
        }
        if (qtdDireita > qtdEsquerda) {
            return Lado.DIREITA;
        }
        if (ladoAnterior == Lado.ESQUERDA
            && areaTotalDireita <= areaTotalEsquerda * FATOR_DESEMPATE_AREA) {
            return Lado.ESQUERDA;
        }
        if (ladoAnterior == Lado.DIREITA
            && areaTotalEsquerda <= areaTotalDireita * FATOR_DESEMPATE_AREA) {
            return Lado.DIREITA;
        }
        return areaTotalEsquerda >= areaTotalDireita ? Lado.ESQUERDA : Lado.DIREITA;
    }

    private void parar(String motivo) {
        swerve.stop();
        pid.reset();
        ladoAtual = Lado.NENHUM;
        Logger.recordOutput("Vision/Gamepiece/State", motivo);
        Logger.recordOutput("Vision/Gamepiece/RequestedVx", 0.0);
        Logger.recordOutput("Vision/Gamepiece/RequestedVy", 0.0);
        Logger.recordOutput("Vision/Gamepiece/TotalDetectadas", 0);
        Logger.recordOutput("Vision/Gamepiece/QtdEsquerda", 0);
        Logger.recordOutput("Vision/Gamepiece/QtdDireita", 0);
        Logger.recordOutput("Vision/Gamepiece/LadoEscolhido", Lado.NENHUM.nome);
        SmartDashboard.putString("Gamepiece/Estado", motivo);
        SmartDashboard.putBoolean("Gamepiece/TemAlvo", false);
        SmartDashboard.putNumber("Gamepiece/TotalDetectadas", 0);
        SmartDashboard.putNumber("Gamepiece/QtdEsquerda", 0);
        SmartDashboard.putNumber("Gamepiece/QtdDireita", 0);
        SmartDashboard.putString("Gamepiece/LadoEscolhido", Lado.NENHUM.nome);
    }

    @Override
    public void end(boolean interrupted) {
        parar("Inativo");
        limelight.disableGamepieceTracking();
    }

    @Override
    public boolean isFinished() {
        return finalizado;
    }
}
