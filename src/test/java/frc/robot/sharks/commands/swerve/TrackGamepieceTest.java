package frc.robot.sharks.commands.swerve;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.LimelightHelpers.RawDetection;
import frc.robot.sharks.commands.swerve.TrackGamepiece.Lado;
import org.junit.jupiter.api.Test;

class TrackGamepieceTest {

    private static RawDetection deteccao(double txnc, double ta) {
        return new RawDetection(0, txnc, 0.0, ta, 0, 0, 0, 0, 0, 0, 0, 0);
    }

    @Test
    void escolheMaiorBolinhaDoLadoComMaisGamepiecesEsquerda() {
        RawDetection[] deteccoes = {
            deteccao(-18.0, 2.5),
            deteccao(-8.0, 6.0),
            deteccao(12.0, 9.0)
        };

        var alvo = TrackGamepiece.selecionarAlvo(deteccoes, 12.0, 9.0, 0.0, Lado.NENHUM);

        assertNotNull(alvo);
        assertEquals(Lado.ESQUERDA, alvo.ladoEscolhido());
        assertEquals(-8.0, alvo.tx(), 1e-9);
        assertEquals(6.0, alvo.area(), 1e-9);
        assertEquals(3, alvo.totalDetectadas());
        assertEquals(2, alvo.qtdEsquerda());
        assertEquals(1, alvo.qtdDireita());
    }

    @Test
    void escolheMaiorBolinhaDoLadoComMaisGamepiecesDireita() {
        RawDetection[] deteccoes = {
            deteccao(-15.0, 8.0),
            deteccao(5.0, 3.0),
            deteccao(14.0, 5.5),
            deteccao(20.0, 2.0)
        };

        var alvo = TrackGamepiece.selecionarAlvo(deteccoes, -15.0, 8.0, 0.0, Lado.NENHUM);

        assertNotNull(alvo);
        assertEquals(Lado.DIREITA, alvo.ladoEscolhido());
        assertEquals(14.0, alvo.tx(), 1e-9);
        assertEquals(5.5, alvo.area(), 1e-9);
        assertEquals(4, alvo.totalDetectadas());
        assertEquals(1, alvo.qtdEsquerda());
        assertEquals(3, alvo.qtdDireita());
    }

    @Test
    void desempataPorMaiorAreaTotalQuandoNaoHaLadoAnterior() {
        RawDetection[] deteccoes = {
            deteccao(-12.0, 2.0),
            deteccao(-6.0, 2.0),
            deteccao(7.0, 4.0),
            deteccao(16.0, 3.5)
        };

        var alvo = TrackGamepiece.selecionarAlvo(deteccoes, 0.0, 1.0, 0.0, Lado.NENHUM);

        assertNotNull(alvo);
        assertEquals(Lado.DIREITA, alvo.ladoEscolhido());
        assertEquals(7.0, alvo.tx(), 1e-9);
        assertEquals(4.0, alvo.area(), 1e-9);
    }

    @Test
    void histereseEvitaOscilacaoQuandoGrupoCruzCentroAoGirar() {
        RawDetection[] deteccoes = {
            deteccao(-20.0, 3.0),
            deteccao(-2.0, 5.0),
            deteccao(3.0, 4.0)
        };

        var alvo = TrackGamepiece.selecionarAlvo(deteccoes, 0.0, 1.0, 0.0, Lado.DIREITA);

        assertNotNull(alvo);
        assertEquals(Lado.DIREITA, alvo.ladoEscolhido());
        assertEquals(1, alvo.qtdEsquerda());
        assertEquals(2, alvo.qtdDireita());
        assertEquals(-2.0, alvo.tx(), 1e-9);
        assertEquals(5.0, alvo.area(), 1e-9);
    }

    @Test
    void trocaDeLadoQuandoOutroLadoTemMaisBolinhasForaDaHisterese() {
        RawDetection[] deteccoes = {
            deteccao(-18.0, 3.0),
            deteccao(-12.0, 4.0),
            deteccao(1.0, 5.0)
        };

        var alvo = TrackGamepiece.selecionarAlvo(deteccoes, 1.0, 5.0, 0.0, Lado.DIREITA);

        assertNotNull(alvo);
        assertEquals(Lado.ESQUERDA, alvo.ladoEscolhido());
        assertEquals(-12.0, alvo.tx(), 1e-9);
        assertEquals(4.0, alvo.area(), 1e-9);
    }

    @Test
    void usaFallbackT2dQuandoRawDetectionsEstaVazio() {
        var alvo = TrackGamepiece.selecionarAlvo(new RawDetection[0], -10.0, 3.2, 0.0, Lado.NENHUM);

        assertNotNull(alvo);
        assertEquals(Lado.ESQUERDA, alvo.ladoEscolhido());
        assertEquals(-10.0, alvo.tx(), 1e-9);
        assertEquals(3.2, alvo.area(), 1e-9);
    }

    @Test
    void aplicaOffsetDeMiraNaDivisaoEsquerdaDireita() {
        // Com TX_ALVO_GRAUS = 5.0, txnc=3.0 fica a esquerda (-2.0) e txnc=4.0 fica a esquerda (-1.0)
        RawDetection[] deteccoes = {
            deteccao(3.0, 2.0),
            deteccao(4.0, 4.5),
            deteccao(10.0, 6.0)
        };

        var alvo = TrackGamepiece.selecionarAlvo(deteccoes, 10.0, 6.0, 5.0, Lado.NENHUM);

        assertNotNull(alvo);
        assertEquals(Lado.ESQUERDA, alvo.ladoEscolhido());
        assertEquals(-1.0, alvo.tx(), 1e-9);
        assertEquals(4.5, alvo.area(), 1e-9);
    }

    @Test
    void ignoraDeteccoesInvalidasERetornaNullSeTudoInvalido() {
        RawDetection[] invalidas = {
            deteccao(Double.NaN, 5.0),
            deteccao(10.0, 0.0),
            deteccao(5.0, 120.0)
        };

        assertNull(TrackGamepiece.selecionarAlvo(invalidas, Double.NaN, 0.0, 0.0, Lado.NENHUM));
    }
}
