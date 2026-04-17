```mermaidsequenceDiagram
    participant User as Utilizador
    participant View as /mag_view/mag_view
    participant Param as ROS_Param_Server
    participant Driver as /mag658_driver/mag658_driver
    participant Sensor as Mag658
    participant TopicData as /mag658_msgs/msg/MagData
    participant Analysis as /mag_analysis/mag_analysis
    participant TopicAnalysis as /mag658_msgs/msg/AnalyzedData

    Driver->>Param: Obtém port e baudrate
    Driver->>Driver: Abre e configura porta série
    Driver->>Sensor: Identificação inicial do sensor
    Sensor-->>Driver: Resposta de identificação

    User->>View: Escolhe iniciar aquisição
    View->>Driver: Service /mag658/set_streaming (true)
    Driver->>Sensor: Iniciar leitura contínua

    loop Enquanto aquisição estiver ativa
        Sensor-->>Driver: Frames com dados
        Driver->>Driver: Validar checksum e interpretar valores
        Driver-->>TopicData: Publicar MagData

        Analysis->>TopicData: Subscrever
        TopicData-->>Analysis: MagData
        Analysis->>Analysis: Processar dados
        Analysis-->>TopicAnalysis: Publicar resultados

        View->>TopicData: Subscrever dados brutos
        View->>TopicAnalysis: Subscrever dados processados
        TopicData-->>View: MagData
        TopicAnalysis-->>View: Resultados de análise
        View->>View: Atualizar interface
    end

    User->>View: Escolhe parar aquisição
    View->>Driver: Service /mag658/set_streaming (false)
    Driver->>Sensor: Parar leitura
```