```mermaid
    flowchart LR

    U[Utilizador]
    PS[ROS Parameter Server]

    R[Robô móvel]
    S[Sensor magnético]

    D[mag658_driver]
    A[mag_analysis]
    L[mag_localization]
    N[mag_navigation]
    V[mag_view]

    T1[/MagData/]
    T2[/AnalyzedData/]
    T3[/TargetData/]
    T4[/cmd_vel/]
    SRV[/SetStreaming/]

    U --> V
    U --> PS

    R --> S
    S --> D

    PS --> D

    D --> T1
    T1 --> A

    A --> T2
    T2 --> L
    T2 --> V

    L --> T3
    T3 --> N
    T3 --> V

    N --> T4
    T4 --> R

    V --> SRV
    SRV --> D
```