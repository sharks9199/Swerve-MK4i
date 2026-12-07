# Sharks SCT v0.4 — controle, visão e diagnóstico

Base: `Sharks_9199_SCT_v0.3_Autonomo_FeedForward.zip`. Preservados os paths/autos, constantes de velocidade de competição, FeedForward adicional do PathPlanner e os laboratórios SCT. Nenhum deploy ou commit realizado.

## Teleop: HeadingController sob demanda
- R3 (pressionar o analógico direito): manter pressionado para segurar o heading atual. O giro manual prevalece; se ainda estiver pressionado quando o giro parar, captura o novo ângulo. Soltar desativa a assistência; a rampa central de movimento permanece.
- Não interfere no PID de rotação do PathPlanner, X-lock, alinhamento L3 ou rastreamento RB. O R3 não era usado na base.
- A aba `SCT | Heading & Drive` permite editar kP/kI/kD, velocidade e aceleração máximas de correção, tolerâncias de ângulo e velocidade, expo (1–4), deadband (0,02–0,20) e habilitar/desabilitar Snap. Ganhos efetivos são publicados separadamente. Os ajustes são de runtime, não são gravados no Constants.java automaticamente. Evitar testes agressivos; começar em velocidade lenta, supervisionado.
- O limite de integral foi restringido a +/-0,5 rad/s de contribuição PID. Correções grandes de referência da visão deslocam o perfil de heading para evitar reação a uma mudança de coordenadas.

## Aviso versus bloqueio
- Watchdog curto (0,10 s) e perda isolada de giroscópio não alimentam o latch de segurança. CAN transitório com feedback numérico finito recebe janela de 0,15 s após estado saudável, com aviso imediato. Sem estado saudável inicial, feedback inválido ou falha persistente dos módulos, a parada permanece. A janela é uma escolha conservadora preliminar, não certificada no hardware.
- Quando há amostras válidas dos módulos e não há amostra válida do gyro, usa cinemática das rodas; ao recuperar o gyro, alinha a referência para evitar salto. A estimativa pode acumular erro durante a reserva; a visão pode corrigi-la. A telemetria distingue o yaw físico e o estimado.
- Se a odometria estiver atrasada por mais de 0,25 s no teleop, desativa heading hold e restringe translação a 0,75 m/s. Troca para referência relativa ao robô (e volta à referência de campo) apenas com sticks neutros. No auto, falta de odometria das rodas por 0,75 s mantém parada crítica; não é seguro continuar seguindo trajetórias sem localização.
- Parada crítica por falha persistente de módulo, controle desconectado, bateria muito baixa/brownout, proteção de inclinação se habilitada, modo desabilitado e E-stop é preservada. O latch crítico mantém rearme BACK com controle neutro e tempo de recuperação. Inclinação permanece desabilitada por padrão, como na base. Proteções SCT/SysId continuam estritas; testes físicos desabilitados por padrão.
- Avisos e bloqueios têm tópicos separados em `SCT | Vision & Safety` e logs AdvantageKit. Um log real é necessário para identificar a causa exata das paradas relatadas.

## AprilTags e yaw
- Em todos os modos, enquanto o pipeline AprilTag está ativo, funde novos frames válidos; prioriza MegaTag1 com yaw independente confiável (inclusive multi-tags distantes dentro dos critérios originais). Em condições de yaw incerto, preserva correção de XY quando válida. MegaTag2 usa orientação fornecida pelo robô, então não é fonte independente de yaw.
- Mantém validação de timestamps, campo, distância, ambiguidade, inovação e velocidade angular; não aplica frames duplicados ou inválidos. Mantém compensação de latência da WPILib, não reseta Pigeon a cada frame. O yaw estimado em `Drive.getHeading()` alimenta odometria, auto, campo e Limelight. Durante tracking de gamepiece, a única câmera não está no pipeline AprilTag.
- Na aba `SCT | Vision & Safety`, `XYScale` 0,5–5, `YawSigmaSingleDeg` 5–45, `YawSigmaMultiDeg` 2–30 ajustam confiança, sem desativar validação. Sigma menor dá mais peso à visão. Contador de fusões de yaw, idade da última, ângulos físico/estimado/câmera, diagnóstico de rejeição e aviso são exibidos.

## Validação
- `bash tools/sct/selftest.sh`: 184 verificações SCT/FeedForward, 28 de política de falhas, 24 de política de visão, total 236. São testes Java independentes, não execução de robô.
- JSON Elastic: 10 abas, 47 widgets novos nas duas abas; validado JSON, grid de 128 px e ausência de sobreposição nas novas abas.
- `bash gradlew test build --offline --no-daemon`: falhou antes de compilar, pois não há Gradle local e `services.gradle.org` não resolve neste ambiente. Compilar em VS Code WPILib e executar em simulação. Não usar diretamente em partida antes de validação em área isolada e teste dos intertravamentos. Não é possível confirmar eliminação de paradas físicas sem logs e teste no robô.
