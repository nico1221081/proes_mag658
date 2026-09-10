# Fluxo geral

Vista de conjunto das duas cadeias e da ligacao entre elas.

**Nota de ambito:** o sensor nunca chegou a ser montado sobre o UAGV. No
diagrama, o Mag658 aparece como fonte dos dados e o UAGV como destino dos
comandos, mas na pratica as duas cadeias correram sempre em separado: a parte
magnetica em bancada, a base do robo por teleoperacao.

```mermaid
flowchart TB

    U[Utilizador]
    PS[ROS Parameter Server]

    S[Mag658]
    R[UAGV: motores e encoders]

    D[mag658_node]
    A[mag_analysis]
    L[mag_localization]
    N[mag_navigation]
    C[uagv_motor_node]
    V[mag_view]

    T1[/"/mag658/data"/]
    T2[/"/mag658/analysis"/]
    T3[/"/mag658/target"/]
    T4[/"/cmd_vel"/]
    T5[/"/odom e /motor/telemetry"/]

    S -- RS-422/USB --> D
    PS --> D
    PS --> C

    D --> T1
    T1 --> A
    T1 -. vetor B .-> L

    A --> T2
    T2 --> L
    T2 --> V

    L --> T3
    T3 --> N
    T3 --> V

    N --> T4
    T4 --> C
    T4 --> V
    C --> R
    R -- encoders --> C
    C --> T5

    U --> V
    V -- set_streaming --> D
    V -- set_detection --> L
    V -- stop_motion --> N
```

Os tres servicos de controlo sao todos `std_srvs/srv/SetBool`. O
`stop_motion` fica no `mag_navigation` e nao no controlador dos motores: e o
`mag_navigation` que gera os comandos, e o controlador ja tem o seu proprio
travao automatico pelo `cmd_timeout_s`. Ficam dois travoes em serie em vez de
dois no mesmo sitio.

Estado de cada bloco:

| Bloco | Estado |
| --- | --- |
| `mag658_node` | Validado com o sensor |
| `mag_analysis` | Validado com dados de campo |
| `mag_localization`, `mag_navigation`, `mag_view` | So bancada |
| `uagv_motor_node` | Validado no robo, por teleoperacao |
