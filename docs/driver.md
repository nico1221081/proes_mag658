# mag658_driver

Le o sensor pela porta serie e publica as medicoes ja convertidas.

A ligacao fisica e em RS-422, atraves de um conversor para USB; do lado do
codigo abre-se um dispositivo serie normal com `termios`.

O node usa duas threads. A de leitura nunca bloqueia por causa do
processamento: se fosse tudo no mesmo ciclo, o tempo gasto a validar checksums
e a publicar seria tempo em que ninguem estaria a esvaziar o buffer do sistema
operativo, e os bytes que chegassem entretanto podiam perder-se.

```mermaid
flowchart TB

    PS[ROS Parameter Server]
    SRV[/std_srvs/srv/SetBool/]
    SENSOR[Mag658 via RS-422/USB]

    subgraph Arranque
        A1[Ler parametros do YAML]
        A2[Abrir e configurar a porta serie]
        A3[REQ_SERIALNO: obter endereco do sensor]
        A4[Aguardar set_streaming ou arrancar se auto_start]
    end

    subgraph read_loop
        R1[Ler bytes da porta serie]
        R2[Maquina de estados DLE/STX ... DLE/ETX]
        R3[Desfazer byte-stuffing do 0x10]
    end

    FILA[Fila FIFO: mutex + condition variable]

    subgraph processing_loop
        P1[Validar checksum de 16 bit]
        P2[Identificar o comando recebido]
        P3[Descodificar mag, acelerometro e temperatura]
        P4[Converter para uT e g; invalidos ficam a NaN]
    end

    T1[/mag658_msgs/msg/MagData/]

    PS --> A1
    SRV --> A4
    A1 --> A2 --> A3 --> A4
    A4 --> SENSOR

    SENSOR --> R1
    R1 --> R2 --> R3 --> FILA
    FILA --> P1 --> P2 --> P3 --> P4
    P4 --> T1
```

O `scan_time_delay` e a pausa *entre* aquisicoes e nao o periodo de
amostragem: o sensor acrescenta a isso o tempo da propria medicao.

Existe um segundo executavel, o `mag658_coms_analysis`, com a mesma
arquitetura mais contadores de comunicacao publicados em
`/mag658/comm_diagnostics`. Usa o mesmo nome de node e a mesma porta serie, por
isso nunca pode correr ao mesmo tempo que este.
