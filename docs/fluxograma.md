```mermaid
flowchart TD
    U[Utilizador]

    PS[ROS Parameter Server]
    P1[port]
    P2[baudrate]

    D[mag658_driver]
    D1[Abrir porta série]
    D2[Identificar sensor]
    D3[Controlar aquisição]
    D4[Ler frames série]
    D5[Validar checksum]
    D6[Interpretar dados]
    D7[Publicar MagData]

    T1[/mag658_msgs/msg/MagData/]

    A[mag_analysis]
    A1[Subscrever dados brutos]
    A2[Pré-processar sinal]
    A3[Calcular residual, features e score]
    A4[Publicar AnalyzedData]

    T2[/mag658_msgs/msg/AnalyzedData/]

    DC[mag_decision]
    DC1[Subscrever resultados da análise]
    DC2[Aplicar regras / limiares]
    DC3[Determinar decisão]
    DC4[Publicar DecisionData]

    T3[/mag658_msgs/msg/DecisionData/]

    V[mag_view]
    V1[Subscrever MagData]
    V2[Subscrever AnalyzedData]
    V3[Subscrever DecisionData]
    V4[Mostrar informação ao utilizador]
    V5[Chamar serviço start/stop]

    S[/mag658_msgs/srv/SetStreaming/]

    U --> V
    U --> PS
    P1 --> D
    P2 --> D
    PS --> D

    D --> D1 --> D2 --> D3 --> D4 --> D5 --> D6 --> D7
    D7 --> T1

    T1 --> A
    A --> A1 --> A2 --> A3 --> A4
    A4 --> T2

    T2 --> DC
    DC --> DC1 --> DC2 --> DC3 --> DC4
    DC4 --> T3

    T2 --> V
    T3 --> V

    V --> V1 --> V2 --> V3 --> V4 --> V5
    V5 --> S
    S --> D
```