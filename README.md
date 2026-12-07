# Base de Programação de um Swerve

> *Este projeto ainda está em desenvolvimento.*

por **G. Tomboly**

## SCT — Sharks Characterization & Tuning (experimental)

Consulte [docs/SCT.md](docs/SCT.md) para instalação, duas bancadas, SysId Compact, dashboard, segurança, testes e limites de validação.

### SCT v0.3 — Base original + autônomo

SCT Swerve, Mechanisms, Physical, Auto Monitor e SysId Compact. FeedForward adicional por força do PathPlanner, com alternativa de kA caracterizado, telemetria por módulo e proteção de agendamento fora do modo Teste. Veja [docs/SCT.md](docs/SCT.md). A estimativa de FF e a execução do autônomo exigem validação no robô.

### SCT v0.4

Controle de heading sob demanda (R3), diagnóstico de CAN/odometria separado das falhas críticas, preferência de visão por yaw confiável e novas abas Elastic. Consulte [o registro da v0.4](docs/ALTERACOES_V04.md) antes de executar no robô.
