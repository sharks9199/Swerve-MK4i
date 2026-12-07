# SCT — Sharks Characterization & Tuning

## Versão experimental 0.1

O SCT foi integrado ao projeto original da Sharks, com dois laboratórios e infraestrutura comum. Os controladores de competição, offsets, velocidades, ganhos de produção, constantes físicas, caminhos e `settings.json` originais foram preservados. **Não faça deploy para teste físico antes de compilar, simular e revisar o procedimento com o responsável pela equipe.**

## Como iniciar (SIM primeiro)

1. Abra a pasta raiz do ZIP no VS Code WPILib 2026. O `Constants.MODO_SIMULACAO` original está em `Mode.SIM`.
2. Execute `./gradlew test build` (Windows: `gradlew.bat test build`). Depois, `./gradlew simulateJava` ou **WPILib: Simulate Robot Code**.
3. Abra o Elastic e importe `src/main/deploy/Sharks_9199_Elastic.json`. As abas Teleoperado, Autônomo e Testes originais permanecem. O SCT acrescenta Swerve, Mechanisms, Physical, Auto Monitor e SysId Compact.
4. Conecte/atribua o controle Xbox ao Driver Station/simulador (porta configurada em `Constants.Controles.PORTA_DRIVER`). Selecione **Test**, habilite o robô simulado, mantenha joysticks neutros e segure LB+RB. `Autorizado` deve ficar verdadeiro. O modo real do SCT vem bloqueado.
5. Escolha o índice de perfil e confirme que o texto "Perfil selecionado" mudou. Ao trocar de perfil os campos retornam aos valores iniciais. Escolha o índice do teste. Digite os ganhos, alvo, duração e limite de tensão (confirme cada campo no Elastic). Os ganhos serão congelados durante o teste.
6. Execute o botão `Executar teste`. Mantenha LB+RB. Para interromper, solte os botões, desabilite pelo Driver Station ou acione Abort. Desative Abort para a próxima tentativa. A malha de competição nunca é recalibrada automaticamente.
7. Analise setpoint, resposta, erro, corrente e tensão. As métricas aparecem após uma execução concluída. `MetricsValid=false` indica que não há métricas válidas do teste atual. A tela mostra a última leitura; `RequestedVoltage=0` ao final. Os gráficos separados podem ter escalas Y diferentes; use também o gráfico de erro e AdvantageScope para sobrepor as séries.
8. Para comparar, repita com o mesmo perfil, tipo de teste, alvo, tensão, duração, carga e condição inicial. Em alguns casos o SCT sugere uma mudança pequena em um ganho; `Carregar sugestão` apenas copia o candidato para os campos, sem movimentar nada. Execute outro teste manualmente. O histórico do painel fica na sessão; logs são gravados pelo AdvantageKit.

## Índices e unidades

| Perfil Swerve | Tipo / alvo | Máximo do alvo | Tensão máxima |
| --- | --- | --- | --- |
| 0: Drive ALL | velocidade em rotações da roda/s (os quatro módulos) | 3 rot/s | 3 V |
| 1: Steer FL | deslocamento relativo em rotações do módulo | 0,15 rot | 2 V |
| 2: Steer FR | igual | 0,15 rot | 2 V |
| 3: Steer BL | igual | 0,15 rot | 2 V |
| 4: Steer BR | igual | 0,15 rot | 2 V |

Os módulos Drive precisam estar alinhados perto de 0 graus; o SCT realiza alinhamento com tensão limitada. Se algum perder alinhamento, aborta. Para Steer, o Drive permanece em tensão zero; somente o módulo escolhido recebe saída. A malha experimental roda no roboRIO/loop Java (em vez do loop interno TalonFX) e usa tensão explícita. **Os ganhos PID não são equivalentes automaticamente aos do Slot0 Phoenix**, embora usem unidades de rotação do mecanismo. Derivada na medição, limitação e anti-windup diferem do controlador nativo. Os valores de partida vêm do `Constants` do módulo FL. Os ganhos de simulação normais existentes também são independentes.

| Perfil Mechanisms (SIM somente) | Alvo | Gravidade |
| --- | --- | --- |
| 0: Elevator | deslocamento relativo em m | constante |
| 1: Arm/Wrist | deslocamento relativo em rot | kG cos(2π posição) |
| 2: Shooter/Flywheel | velocidade rot/s | nenhuma |
| 3: Intake/Feeder | velocidade rot/s | nenhuma |
| 4: Climber | deslocamento relativo em m | constante |

A bancada de mecanismos é um modelo didático isolado, não uma representação dos componentes físicos do robô. Ela simula atrito, inércia, compensação gravitacional e carga. O fator de carga de 0,5 a 2 altera kA e kG do modelo, sem modificar os ganhos candidatos. Alterações de carga só entram no próximo teste. O braço considera 0 rot na horizontal, 0,25 rot na vertical. O elevador e climb têm curso limitado. O software original tem um Intake vazio e mecanismos apenas visuais; por isso nenhum atuador real de mecanismo foi conectado. Antes de criar adaptadores, implemente IO real/sim, sensores, limites físicos e estratégia segura contra queda (freio mecânico/retentor quando necessário). O simples corte de tensão não é garantia de segurança em mecanismos verticais.

| Teste | Comportamento |
| --- | --- |
| 0 — Step | Degrau de velocidade ou posição, PID + FF, mede rise time, overshoot, settling, erro e saturação |
| 1 — Ramp+ | Quasistatic: rampa positiva de tensão |
| 2 — Ramp- | Quasistatic: rampa negativa |
| 3 — Dynamic+ | Degrau positivo de tensão |
| 4 — Dynamic- | Degrau negativo de tensão |
| 5 — Perfil | Referência suave quíntica (65% da duração, restante em hold), incluindo velocidade/aceleração para FF kV/kA; RMSE contra referência instantânea |

Duração entre 0,5 e 4 s; tensão mínima de 0,25 V, máxima do perfil. Inicie com tensão e alvo baixos. Nos testes 1–4 o alvo não é usado; somente a tensão limite e duração. Em mecanismos verticais, tensão positiva abaixo do necessário para compensar gravidade pode fazer o mecanismo descer; escolha condições que gerem movimentos nos dois sentidos sem atingir limites. Se o teste for abortado, ele não alimenta a regressão. Não prolongue testes apenas para obter um ajuste.

## Diagnóstico, identificação e exportação

A análise usa métricas observadas, não IA generativa. Sugestões de ajuste são hipóteses, não diagnóstico garantido. Saturação, ruído, folga mecânica e erros de sensor podem imitar problemas de PID. Em particular, kI não deve ser usado para compensar um FF incorreto sem análise.

A identificação usa regressão de tensão aplicada em função de `sign(v)`, velocidade e aceleração; inclui 1 ou cos(2πq) para gravidade. A aceleração é estimada por diferença central de velocidade. Exige pelo menos 30 amostras úteis, movimento em ambos os sentidos e condicionamento suficiente; rejeita coeficientes incompatíveis ou ajuste com R² abaixo de 0,80 ou RMSE acima de 0,75 V. O ajuste é por módulo, com até 16 traços por grupo. Os traços de cargas simuladas distintas não são misturados. R² é do conjunto ajustado, não validação independente. Realize um novo teste de confirmação e compare sob várias cargas. Os valores `FitKS` etc. são do primeiro canal; `Fit` contém todos os canais. Não copie um resultado FL para os quatro módulos automaticamente.

`RiseTime=-1` ou `SettlingTime=-1` significa não medido/não atingido na janela; o perfil suave não usa rise time de degrau. Score é uma métrica heurística, comparável apenas com a mesma configuração de teste. A proposta de otimização é assistida, não busca autônoma repetitiva. Os limites operacionais de competição não foram alterados.

O painel `Export` apresenta o candidato para cópia manual. Só depois de revisão e validação, converta a unidade se necessário e atualize o código. Para Drive em rotações/s da roda, `kV [V/(m/s)] = kV [V/(rot/s)]/(2πr)` e `kA [V/(m/s²)] = kA [V/(rot/s²)]/(2πr)`. Com `r=0,0482 m`, a circunferência é ~0,303 m. kS permanece em V. Não duplique a compensação de aceleração entre Slot0 e PathPlanner. O FF adicional de autônomo está habilitado nesta versão, inicialmente pelo modelo físico ideal de força do Kraken X60. Um kA medido e convertido para V/(m/s²) pode substituir esse modelo. Ambos são exclusivos; não somar com kA do Slot0. A exportação não edita `Constants.java` nem o `settings.json` automaticamente.

## Caracterização física e autônomo

A aba Physical compara o código Java com o PathPlanner, incluindo massa, MOI, raio, redução e COF. No ZIP original: massa Java 34,3 kg x PathPlanner 29,3 kg, MOI 2,491 x 2,128 kg·m² e COF 1,10 x 1,15. Nesta versão ambos usam a massa anteriormente informada pela equipe de 20,4 kg, MOI estimado 2,491 kg·m², COF 1,10, raio 0,0482 m e redução 6,75. Confirme novamente massa e MOI antes do deploy. A ferramenta não adivinha massa/inércia/aderência. O teste passivo de raio usa rotação medida das rodas e distância externa, em REAL desabilitado: marque o início com rodas alinhadas, mova em linha reta sem derrapar com supervisão, pare, informe a distância externa medida e calcule. O SCT rejeita sinais inconsistentes e dispersão acima de 8%; nenhum raio é aplicado automaticamente. Atenção à movimentação manual do robô pesado e ao freio dos módulos.

A aba Auto Monitor é somente telemetria, durante o autônomo, com erro de posição e de heading contra o alvo atual do PathPlanner/correção final, estado de configuração, modelo FF e tensão adicional solicitada aos quatro módulos. O algoritmo de FF reside em Drive/DriveFeedforwardUtil, não no monitor. As trajetórias e o comando TrackGamepiece permanecem inalterados. O HeadingController existente já disponibiliza `HeadingTuning/*` para ajuste e gráficos; a calibração automática dedicada de heading, slip current, MOI e controle de trajetória permanece para versões seguintes. O SCT também não implementa DGPM ou hardware de mecanismos nesta entrega, pois são projetos distintos e não há especificação atual de novos atuadores no ZIP.

## Arquivos principais

- `sct/SCT.java`: entrada, registro dos laboratórios, auditoria física e raio.
- `sct/core/Lab.java`: execução de testes, snapshot, segurança comum, NT, histórico e logs.
- `sct/core/SctMath.java`: controlador, anti-windup, análise de respostas, referência suave, identificação e sugestão.
- `sct/swerve/SwerveLab.java`: teste dos quatro motores de tração e direção individual.
- `sct/mechanisms/MechanismLab.java`: bancada simulada de cinco perfis.
- `Drive`/`Module`/`ModuleIO*`: hooks isolados de leitura/tensão para SCT.
- `Robot`/`RobotContainer`: ciclo de vida e cancelamento nas transições de modo.
- `SwerveCommands`: comando padrão para as saídas em vez de manter posição fora de Teleop.
- `Sharks_9199_Elastic.json`: layout original + abas SCT.

## Segurança e limites desta entrega

REAL vem com `Constants.Seguranca.SCT_REAL_HABILITADO=false`. Para habilitar após revisão, só em teste supervisionado com área isolada e procedimento físico adequado, inicialmente em bancada apropriada para teste de direção e com o chassi impedido de causar acidentes. Requer TEST habilitado, sem FMS, LB+RB, joysticks neutros, sensores saudáveis, limites de corrente/velocidade/tensão e DriveSafety. O comando tem requisito exclusivo do Drive. Qualquer mudança de modo, soltura da autorização, falha ou timeout interrompe o teste. Os limites são conservadores preliminares, não uma certificação de segurança. Nenhum teste automatizado é executado sem novo pedido do operador. A proteção de inclinação original está desativada; não foi habilitada sem calibração do Pigeon. A simulação de módulos não reproduz fielmente carga, aderência ou corrente real.

## Validação realizada

- `bash tools/sct/selftest.sh`: 137 verificações passaram em Java 17 (JDK 21 compilando com `--release 17`); teste sem dependências FRC.
- Novos testes JUnit incluídos em `src/test/java/frc/robot/sharks/sct/SctMathTest.java`.
- JSON validado; quatro abas novas verificadas sem sobreposição de widgets.
- `bash gradlew test --offline`: bloqueado no download do Gradle 8.11 (`UnknownHostException: services.gradle.org`). **Build WPILib/Phoenix, execução do simulador, importação visual no Elastic e hardware ainda não foram validados neste ambiente.**
- Sem deploy e sem commit em repositório remoto.

Referências técnicas: WPILib SysId (https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/index.html), WPILib commands (https://docs.wpilib.org/en/stable/docs/software/commandbased/commands.html), Elastic widgets (https://frc-elastic.gitbook.io/docs/additional-features-and-references/widgets-list-and-properties-reference).

## SysId Compact — espaços reduzidos (v0.2 experimental)

A aba `SCT | SysId Compact` é independente do SysId WPILib convencional e do Swerve Lab. Ela usa identificação própria por tensão aplicada, velocidade e aceleração das rodas em pequenas passagens em linha reta. Não é um substituto validado do SysId oficial e não exporta arquivos no formato do analisador WPILib. Não altera ganhos de competição. Os quatro módulos são analisados separadamente, em unidades de rotação da roda (V, V/(rot/s), V/(rot/s²)).

### Como usar

1. Compile e valide primeiro em simulação. O bloqueio `SCT_REAL_HABILITADO=false` permanece. Para teste real, o responsável deve revisar o código, o espaço livre, a distância de parada, os riscos de colisão e o método de interrupção. Isole a área e mantenha folga física adicional em todos os lados, inclusive para o tamanho do chassi. Não teste perto de pessoas ou paredes.
2. Posicione o robô com as quatro rodas alinhadas a 0° (tolerância 5°), parado e com a área livre à frente ou atrás, dependendo do teste. O SCT não movimenta o robô para alinhar antes do teste nem retorna automaticamente. Se necessário alinhe previamente com o procedimento convencional, em área adequada.
3. Abra o Elastic e importe o JSON atualizado. Na nova aba, escolha orçamento de percurso por roda (0,25–2 m; padrão 0,75 m), tensão (0,5–2 V; padrão 1,5 V) e duração máxima da excitação (0,4–1,5 s; padrão 1 s). Esses limites são preliminares, não uma garantia de segurança. O orçamento não é o comprimento da sala.
4. Selecione o tipo 0 (rampa frente), 1 (rampa ré), 2 (pulso frente), 3 (pulso ré). Em TEST habilitado, sem FMS, com joysticks neutros e LB+RB pressionados, clique em Executar passagem. Mantenha a autorização também durante a observação da parada. Soltar a autorização ou acionar Abort encerra a saída e descarta os dados da passagem. Desative Abort manualmente antes da próxima execução.
5. Aguarde a parada. Desabilite o robô antes de reposicioná-lo manualmente; repita os quatro tipos e mantenha as condições de carga, piso e configuração consistentes. Até três passagens aceitas por tipo são acumuladas na sessão. Zerar sessão descarta todos os dados acumulados, sem comandar motores; use quando mudar o mecanismo, piso, carga ou configuração. O comando possui requisito exclusivo Drive, portanto não roda junto com o Swerve Lab.
6. O gráfico mostra percurso acumulado máximo entre as rodas, velocidade máxima, tensão FL e velocidades individuais. O corte ocorre antes de atingir o orçamento, usando reserva heurística de 0,15 m + 0,35 s × velocidade máxima, ou ao chegar a 0,55 m/s, ou ao terminar a duração configurada. O programa solicita saída zero e monitora a parada por até 1,5 s. Uma velocidade acima de 0,75 m/s, giro do chassi superior a 5°, desalinhamento, falha de sensores, corrente fora do limite ou percurso atingido descarta a passagem. O orçamento usa a maior soma de incrementos absolutos entre as rodas: o movimento de retorno não cancela a distância anterior.
7. Só são acumuladas passagens com pelo menos 12 amostras, pelo menos 8 em movimento no sentido correto e variação mínima de velocidade de 0,12 rot/s em todas as rodas. O ajuste exige dados dos quatro tipos e utiliza a regressão `SctMath.fit`, com rejeição por insuficiência de amostras, falta de excitação, condicionamento ruim, coeficientes inválidos, R² < 0,80 ou RMSE > 0,75 V. Se não houver dados suficientes, não aumente tensão ou percurso além do espaço seguro; use mais espaço e o SysId convencional.
8. Os campos numéricos de resultado são apenas do FL; o relatório de texto fornece os quatro módulos. `FitValid` significa que os quatro ajustes passaram pelos filtros mínimos, não que a caracterização foi validada em hardware. Valide em testes independentes, especialmente antes de extrapolar para velocidades de competição. kA costuma ser mais difícil de estimar em passagens curtas. Nada é aplicado automaticamente.

**Limitação de segurança:** o percurso de roda não mede diretamente a posição do chassi, não detecta obstáculos, não garante distância de parada e pode divergir devido a derrapagem, deformação ou erro de sensores. Saída zero não é frenagem ativa garantida. O controle pode parar depois do limite por inércia, latência ou falha. A margem de parada é heurística e deve ser ampliada fisicamente conforme o robô/piso. O operador deve manter uma área isolada e supervisionada. O modo não é apropriado para testar velocidade máxima, aceleração máxima, aderência ou obter dados de alta velocidade em espaço pequeno. Nenhum deploy físico ou teste completo de integração foi executado nesta versão.

Arquivos novos: `sct/compact/CompactSysId.java`, `sct/compact/CompactMath.java`. A matemática tem testes independentes em `tools/sct/SctSelfTest.java`.

### Autônomo com FF (v0.3)

O PathPlanner fornece vetores de força em coordenadas do robô. A tensão adicional ideal por newton é V_nom * raio / (torque de stall * redução). A projeção na direção pedida de cada roda preserva tração e frenagem; a otimização e o cosseno de alinhamento corrigem a tensão final. O kV/kS já existente no TalonFX não é duplicado. O modelo é uma estimativa, não SysId medido. Limite adicional ±2 V, desligamento quando segurança, rampa ou dessaturação alteram substancialmente a solicitação, e zero quando o setpoint da roda é zero. O limite não substitui as proteções do motor.

`FF_KA_VOLTS_POR_MPS2 = 0` seleciona o modelo de força; um valor positivo **medido** seleciona o caminho de aceleração do PathPlanner. `FF_AUTONOMO_HABILITADO = false` desativa somente a tensão adicional, preservando kS/kV do TalonFX. Não ajuste em partida.

No Auto Monitor, confira `ConfigReady`, `FFPermitido`, `FFModelo`, `Status`, gráficos FL/FR/BL/BR e erro de pose. As tensões são pedidos adicionais enviados ao controlador, não medição da tensão total. Se o perfil for limitado por segurança, a compensação adicional pode ficar zero. Ao encerrar ou abortar o autônomo, a saída e os alvos são limpos. O botão Run do SCT e do SysId convencional não toma posse do Swerve fora das condições de Teste.

Primeiro valide AutoSquare em SIM, selecione no chooser, confira início da odometria, quatro segmentos e correções, ambas as alianças. Depois compare logs FF desligado/ligado no mesmo trajeto, com área isolada, supervisão e e-stop disponível. O SysId convencional e SCT físico permanecem bloqueados por padrão. Não trate uma correção que deu Timeout como sucesso. O projeto ainda requer compilação completa com WPILib/Gradle e teste físico.

## Atualização v0.4

Consulte [ALTERACOES_V04.md](ALTERACOES_V04.md) para a política revisada de avisos versus bloqueios, controle de heading por R3, fusão contínua de yaw via MegaTag1 e as abas de ajuste `SCT | Heading & Drive` e `SCT | Vision & Safety`. As regras estritas de caracterização permanecem.
