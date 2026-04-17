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

    A[/mag_analysis/mag_analysis/]
    A1[Subscrever dados brutos]
    A2[Processar e analisar]
    A3[Publicar resultados]

    V[/mag_view/mag_view/]
    V1[Subscrever dados]
    V2[Mostrar informação ao utilizador]
    V3[Chamar serviço start/stop]

    S[/mag658_msgs/srv/SetStreaming/]

    U --> V
    U --> PS
    P1 --> D
    P2 --> D
    PS --> D

    D --> D1 --> D2 --> D3 --> D4 --> D5 --> D6 --> D7
    D7 --> T1

    T1 --> A --> A1 --> A2 --> A3 --> V

    V --> V1 --> V2 --> V3 --> S
    
    S --> D
```