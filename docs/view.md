# mag_view

Consola de operador. Mostra o estado da cadeia e e o unico node que chama
servicos.

Junta as duas coisas que faziam falta durante os ensaios: ver o que esta a
acontecer sem ler logs, e ligar ou desligar coisas sem escrever tres
`ros2 service call` seguidos.

```mermaid
flowchart TB

    U[Utilizador]

    T2[/mag658_msgs/msg/AnalyzedData/]
    T3[/mag658_msgs/msg/TargetData/]
    T4[/"/cmd_vel"/]

    V[mag_view]
    V1[Guardar ultima mensagem de cada topico]
    V2[Redesenhar o ecra a 5 Hz]
    V3[Ler teclas em modo cbreak]
    V4[Chamar servicos de forma assincrona]

    S1[/"/mag658/set_streaming"/]
    S2[/"/mag658/set_detection"/]
    S3[/"/uagv/stop_motion"/]

    T2 --> V
    T3 --> V
    T4 --> V
    U --> V3

    V --> V1 --> V2
    V3 --> V4

    V4 --> S1
    V4 --> S2
    V4 --> S3
```

Os tres servicos sao `std_srvs/srv/SetBool`. As chamadas sao assincronas de
proposito: com uma chamada bloqueante, carregar numa tecla com um node em baixo
deixava a consola presa.

**Estado:** implementado e exercitado em bancada. Nunca correu com a cadeia
real.
