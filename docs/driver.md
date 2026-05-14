```mermaid
    flowchart TB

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
    S[/mag658_msgs/srv/SetStreaming/]

    PS --> P1
    PS --> P2
    P1 --> D
    P2 --> D
    PS --> D

    D --> D1 --> D2 --> D3 --> D4 --> D5 --> D6 --> D7
    D7 --> T1

    S --> D
```