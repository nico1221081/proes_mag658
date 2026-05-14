```mermaid
flowchart TB

    U[Utilizador]

    T2[/mag658_msgs/msg/AnalyzedData/]
    T3[/mag658_msgs/msg/DecisionData/]

    V[mag_view]
    V2[Subscrever AnalyzedData]
    V3[Subscrever DecisionData]
    V4[Mostrar informação ao utilizador]
    V5[Chamar serviço start/stop]

    S[/mag658_msgs/srv/SetStreaming/]

    U --> V
    T2 --> V
    T3 --> V

    V --> V2 --> V3 --> V4 --> V5
    V5 --> S
```