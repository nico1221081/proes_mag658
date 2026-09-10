# mag_localization_py

Estimativa de presenca e direcao aproximada de um alvo magnetico.

## Topicos

Subscreve:

- `/mag658/data`: `mag658_msgs/msg/MagData` (vetor cru, para o fundo por eixo)
- `/mag658/analysis`: `mag658_msgs/msg/AnalyzedData` (score e residual)

Publica:

- `/mag658/target`: `mag658_msgs/msg/TargetData`

Servico:

- `/mag658/set_detection`: `std_srvs/srv/SetBool`

## Como Funciona

O `mag_analysis` decide amostra a amostra. Este node acrescenta duas
coisas: memoria do vetor, para dar direcao, e histerese, para nao
declarar alvo em cada oscilacao curta do sinal.

1. Mediana movel de `Bx`, `By` e `Bz` como fundo por eixo.
2. Vetor de anomalia `dB = B - fundo`.
3. Alvo confirmado quando o score passa `enter_threshold` durante
   `min_event_samples` amostras seguidas e o residual chega a
   `min_residual_microtesla`.
4. Alvo fechado quando o score cai abaixo de `exit_threshold`.
5. Direcao publicada: `atan2(dBy, dBx)` no referencial do sensor.

A direcao e uma aproximacao grosseira. O campo de um dipolo nao aponta
para a fonte, excepto em casos particulares.

## Parametros

- `background_samples` (500): janela do fundo por eixo.
- `short_window` (5): amostras minimas antes de comecar a estimar.
- `enter_threshold` (6.0) e `exit_threshold` (3.0): histerese do score.
- `min_event_samples` (3): amostras seguidas para confirmar um alvo.
- `min_residual_microtesla` (0.2): residual minimo, em uT.
- `detection_enabled_at_start` (false).

## Estado

Implementado e a compilar. **Ainda nao validado com o sensor ligado.**
