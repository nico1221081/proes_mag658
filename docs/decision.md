```mermaid
flowchart TB

    T2[/mag658_msgs/msg/AnalyzedData/]

    DC[mag_decision]
    DC1[Subscrever resultados da análise]
    DC2[Aplicar regras / limiares]
    DC3[Determinar decisão]
    DC4[Publicar DecisionData]

    T3[/mag658_msgs/msg/DecisionData/]

    T2 --> DC
    DC --> DC1 --> DC2 --> DC3 --> DC4
    DC4 --> T3
```