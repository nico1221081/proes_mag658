# mag_localization

Estima se ha um alvo magnetico e de que lado esta.

Precisa de duas entradas. Do `/mag658/analysis` vem o score, que ja diz se o
campo se afastou do fundo; do `/mag658/data` vem o vetor magnetico, sem o qual
nao ha como estimar direcao, porque o modulo do campo e escalar. As duas
mensagens sao emparelhadas pelo `packet_number`.

Sobre a decisao do `mag_analysis`, este node acrescenta histerese, duracao
minima e um residual minimo em valor absoluto. Sem isso, num ambiente muito
silencioso o sigma desce tanto que uma oscilacao de dezenas de nT passa o
limiar.

```mermaid
flowchart TB

    T1[/mag658_msgs/msg/MagData/]
    T2[/mag658_msgs/msg/AnalyzedData/]
    SRV[/std_srvs/srv/SetBool/]

    L[mag_localization]
    L1[Fundo por eixo: mediana movel de Bx, By, Bz]
    L2[Vetor de anomalia: dB = B - fundo]
    L3[Histerese, duracao minima e residual minimo]
    L4[Direcao: atan2 dBy, dBx]
    L5[Publicar TargetData]

    T3[/mag658_msgs/msg/TargetData/]

    T1 --> L
    T2 --> L
    SRV --> L

    L --> L1 --> L2 --> L3 --> L4 --> L5
    L5 --> T3
```

A direcao publicada e uma aproximacao grosseira: o campo de um dipolo nao
aponta para a fonte, excepto em posicoes particulares. Serve para dar um
sentido de rotacao ao robo, nao para localizar o objeto.

**Estado:** implementado e exercitado em bancada com dados reproduzidos. Nunca
foi ligado ao sensor.
