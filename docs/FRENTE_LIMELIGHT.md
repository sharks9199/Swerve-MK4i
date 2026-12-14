# Nova frente: Limelight

A frente antiga era o lado da bateria. A câmera está 90° à direita dessa referência. Agora +X do robô aponta para a câmera e +Y para a bateria. O sentido angular da WPILib não muda: horário negativo, anti-horário positivo.

## Swerve

| Nova posição | Posição antiga | Drive / steer / CANcoder | Magnet offset (rotações) |
| --- | --- | --- | --- |
| FL | FR | 3 / 4 / 10 | -0.45458984375 |
| FR | BR | 7 / 8 / 12 | -0.116455078125 |
| BL | FL | 1 / 2 / 9 | 0.11328125 |
| BR | BL | 5 / 6 / 11 | 0.449462890625 |

Cada offset foi convertido somando 0.25 rotação e normalizando para [-0.5, 0.5). As inversões permanecem associadas aos respectivos motores físicos. A ordem lógica FL/FR/BL/BR é preservada para odometria, feedforward e PathPlanner. O giroscópio continua medindo variações de yaw; sua montagem e inicialização não foram alteradas.

## START e simulação

START redefine apenas a referência do piloto, sem zerar a pose de campo. Com o robô parado e apontando a Limelight para a direção desejada, pressione START; `Drive/DriverHeadingDeg` deve indicar 0. A referência inicial do piloto agora é 0° (antes -90°).

O modelo GLB existente, após a rotação X=90° de config.json, já tem a bateria no lado +Y (verificado na geometria Robot Battery). Com a câmera à direita do lado da bateria, a nova frente corresponde a +X. Não gire novamente o GLB; os componentes articulados mantêm suas transformações. A câmera simulada utiliza as coordenadas convertidas dos pipelines, em 2D; altura e pitch não são simulados pelo modelo de visão atual.

## Limelight física — etapa obrigatória

Importe os dois arquivos .vpr atualizados na interface da Limelight (ou altere os campos de Robot-Space Pose nos dois pipelines ativos), antes de habilitar o robô:

| Campo | Valor |
| --- | --- |
| LL Forward | 0.169769 m |
| LL Right | 0.065195 m |
| LL Up | 0.537 m |
| LL Roll | 0° |
| LL Pitch | 14° |
| LL Yaw | 0° |

A câmera física não recebe esses arquivos pelo deploy do roboRIO. Os valores foram convertidos dos pipelines enviados; confirme as dimensões na montagem real. A pose de visão antiga não deve ser usada com o novo sistema de referência.

## Verificação

1. Execute `gradlew.bat test` e a simulação no VS Code. Confira o sentido de +X, +Y, e o modelo 3D em AdvantageScope. Pressione START parado; empurre o joystick esquerdo para frente.
2. No robô real, apoie o chassi com todas as rodas suspensas e em segurança, confirme CAN IDs e os offsets no dashboard. Com as rodas orientadas para o lado da câmera, os quatro encoders devem indicar 0° (ou ±180° se a roda estiver invertida). Verifique os sentidos de drive/steer em baixa potência.
3. Com a Limelight configurada, valide a odometria e as AprilTags com uma pose de campo conhecida. Depois teste em baixa velocidade, com área livre.
4. As trajetórias e ângulos do PathPlanner não foram modificados: heading 0° agora corresponde à câmera; revise os ângulos inicial/final e Rotation Targets dos autos antigos se quiser conservar a orientação física anterior (nesse caso, subtraia 90° dos headings antigos, não das tangentes de trajetória).

A compilação/teste neste ambiente não pôde ser executada: o Gradle Wrapper não conseguiu baixar a distribuição (rede indisponível). Não houve validação em hardware nem execução gráfica do AdvantageScope.
