# Sequencia de funcionamento

Do arranque do driver ate a paragem, com a cadeia toda ligada.

Os participantes sao nodes e o sensor. Os topicos aparecem como mensagens
entre eles, e nao como participantes: um topico nao e um interveniente, e o
nome do canal por onde a mensagem passa.

```mermaid
sequenceDiagram
    autonumber
    participant U as Utilizador
    participant V as mag_view
    participant D as mag658_node
    participant S as Mag658
    participant A as mag_analysis
    participant L as mag_localization
    participant N as mag_navigation
    participant C as uagv_motor_node

    D->>S: REQ_SERIALNO
    S-->>D: REP_SERIALNO (endereco e n.o de serie)

    U->>V: tecla s
    V->>D: /mag658/set_streaming (true)
    D->>S: REQ_SCAN_AUTO_RESULT

    U->>V: tecla d
    V->>L: /mag658/set_detection (true)

    loop Enquanto a aquisicao estiver ativa
        S-->>D: REP_SCAN_AUTO_RESULT
        D->>D: Validar checksum e converter para uT e g
        D-->>A: /mag658/data (MagData)
        D-->>L: /mag658/data (vetor B, para o fundo por eixo)

        A->>A: Fundo, residual, sigma e score
        A-->>L: /mag658/analysis (AnalyzedData)
        A-->>V: /mag658/analysis

        L->>L: Histerese, vetor de anomalia e direcao
        L-->>N: /mag658/target (TargetData)
        L-->>V: /mag658/target

        N->>C: /cmd_vel (Twist)
        C->>C: PID por roda, PWM e odometria
        C-->>V: /cmd_vel

        V->>V: Redesenhar o ecra
    end

    U->>V: tecla p
    V->>N: /uagv/stop_motion (true)

    U->>V: tecla S
    V->>D: /mag658/set_streaming (false)
    D->>S: REQ_CANCEL_OP
```

Notas de leitura:

- as setas a cheio sao pedidos ou publicacoes, as tracejadas sao respostas e
  recepcoes por subscricao;
- os tres servicos sao `std_srvs/srv/SetBool`;
- o `mag_localization` recebe duas coisas: o score do `/mag658/analysis` e o
  vetor magnetico do `/mag658/data`. Precisa das tres componentes para
  estimar direcao, que o modulo do campo nao da;
- a partir do `mag_navigation` para a frente, nada disto chegou a correr com
  hardware: o sensor nunca foi montado no robo.
