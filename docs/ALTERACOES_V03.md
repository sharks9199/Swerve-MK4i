# Sharks 9199 | SCT v0.3 — alterações sobre a base original

Base: Swerve-MK4i-mainCodeWithSimulation (1)(3).zip. Comparação por conteúdo: os arquivos da base anterior (2)(1) são idênticos aos desta base. Foram reaplicadas as diferenças do SCT v0.2 diretamente sobre a nova base e adicionadas as mudanças de autônomo.

## Autônomo e parâmetros

- FF adicional habilitado: modelo de força ideal Kraken X60, com opção de substituir por kA medido (V/(m/s²)). Limite adicional ±2 V. Ganhos internos kS/kV preservados, kA do Slot0 explicitamente zero. Não é uma calibração física.
- Correção de sinal e de alinhamento do módulo, bloqueio por derating, saturação cinemática ou diferença excessiva causada pelos limitadores; zero quando a velocidade pedida da roda é zero.
- `SCT | Auto Monitor`: erros de pose, estado da configuração, modelo FF, status, gráficos de tensão adicional FL/FR/BL/BR.
- Encerramento do comando autônomo limpa saídas e alvos; comandos de calibração não disputam o Swerve fora do modo Teste autorizado.
- Massa 20,4 kg (valor previamente informado), MOI estimado 2,491 kg·m² preservado do Java, COF 1,10, raio 0,0482 m, redução 6,75 e geometria 21 pol sincronizados no PathPlanner. Confirme a massa e MOI.
- Velocidades, acelerações, ganhos de PID de competição e todos os arquivos .auto/.path foram preservados. `maxDriveSpeed` no GUI permanece 4,2 m/s como teto de planejamento conservador, distinto do limite físico teórico de 5,3 m/s do Java.

## Validação executada

- `bash tools/sct/selftest.sh`: 184 verificações independentes aprovadas (inclui SCT, Compact e FF).
- Validação estática dos JSONs: 3 abas originais intactas, 5 abas SCT com 151 widgets sem sobreposição.
- AutoSquare: quatro caminhos conectados, nomes de correção correspondentes, velocidades finais zero, resetOdom ativo. Arquivos de trajetória idênticos aos originais.
- `bash gradlew test build --no-daemon`: falhou antes da compilação com `UnknownHostException: services.gradle.org` ao buscar Gradle 8.11. JUnit completo, simulação WPILib e teste no robô não executados. Não há garantia de funcionamento físico.

## Arquivos modificados/criados

- MODIFICADO: `.github/workflows/ci.yml`
- MODIFICADO: `README.md`
- NOVO: `docs/SCT.md`
- MODIFICADO: `src/main/deploy/Sharks_9199_Elastic.json`
- MODIFICADO: `src/main/deploy/pathplanner/settings.json`
- MODIFICADO: `src/main/java/frc/robot/Robot.java`
- MODIFICADO: `src/main/java/frc/robot/sharks/Constants.java`
- MODIFICADO: `src/main/java/frc/robot/sharks/RobotContainer.java`
- MODIFICADO: `src/main/java/frc/robot/sharks/commands/swerve/SwerveCommands.java`
- NOVO: `src/main/java/frc/robot/sharks/sct/SCT.java`
- NOVO: `src/main/java/frc/robot/sharks/sct/compact/CompactMath.java`
- NOVO: `src/main/java/frc/robot/sharks/sct/compact/CompactSysId.java`
- NOVO: `src/main/java/frc/robot/sharks/sct/core/Lab.java`
- NOVO: `src/main/java/frc/robot/sharks/sct/core/SctMath.java`
- NOVO: `src/main/java/frc/robot/sharks/sct/mechanisms/MechanismLab.java`
- NOVO: `src/main/java/frc/robot/sharks/sct/swerve/SwerveLab.java`
- MODIFICADO: `src/main/java/frc/robot/sharks/subsystems/swerve/Drive.java`
- MODIFICADO: `src/main/java/frc/robot/sharks/subsystems/swerve/control/DriveFeedforwardUtil.java`
- MODIFICADO: `src/main/java/frc/robot/sharks/subsystems/swerve/module/Module.java`
- MODIFICADO: `src/main/java/frc/robot/sharks/subsystems/swerve/module/ModuleIO.java`
- MODIFICADO: `src/main/java/frc/robot/sharks/subsystems/swerve/module/ModuleIOReal.java`
- MODIFICADO: `src/main/java/frc/robot/sharks/subsystems/swerve/module/ModuleIOSim.java`
- NOVO: `src/test/java/frc/robot/sharks/sct/SctMathTest.java`
- MODIFICADO: `src/test/java/frc/robot/sharks/subsystems/swerve/control/DriveFeedforwardUtilTest.java`
- NOVO: `tools/sct/SctSelfTest.java`
- NOVO: `tools/sct/selftest.sh`
- NOVO: `docs/ALTERACOES_V03.md`
