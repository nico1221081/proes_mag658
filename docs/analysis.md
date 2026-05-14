```mermaid
flowchart TB

    T1[/mag658_msgs/msg/MagData/]

    A[mag_analysis]
    A1[Subscrever dados brutos]
    A2[Pré-processar sinal]
    A3[Calcular residual, features e score]
    A4[Publicar AnalyzedData]

    T2[/mag658_msgs/msg/AnalyzedData/]

    T1 --> A
    A --> A1 --> A2 --> A3 --> A4
    A4 --> T2
```