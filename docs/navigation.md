# mag_navigation

Converte a estimativa de alvo em comandos de velocidade.

A lei de controlo e simples de proposito: enquanto houver alvo, roda para
alinhar com a direcao estimada; so depois de alinhado e que avanca. Nao ha
aproximacao por gradiente nem paragem a uma distancia definida, porque a
estimativa disponivel e uma direcao aproximada e nao uma distancia.

```mermaid
flowchart TB

    T3[/mag658_msgs/msg/TargetData/]
    SRV[/std_srvs/srv/SetBool/]

    N[mag_navigation]
    N1{Travado, sem alvo ou estimativa velha?}
    N2[Publicar zeros]
    N3{Erro angular acima da tolerancia?}
    N4[So rodar]
    N5[Rodar e avancar]

    T4[/"/cmd_vel"/]

    T3 --> N
    SRV --> N

    N --> N1
    N1 -- sim --> N2
    N1 -- nao --> N3
    N3 -- sim --> N4
    N3 -- nao --> N5

    N2 --> T4
    N4 --> T4
    N5 --> T4
```

Sem alvo publica zeros, o que nao e o mesmo que deixar de publicar: manter o
fluxo de comandos evita que o controlador dos motores entre em paragem por
falta de comandos.

Ha tres travoes independentes:

1. o servico `/uagv/stop_motion`, que fica travado ate ser libertado;
2. o `target_timeout_s`, se o `mag_localization` deixar de publicar;
3. o `cmd_timeout_s` do `motor_driver`, que corta os motores 0,5 s depois do
   ultimo comando. Este ultimo esta fora deste node e funciona mesmo que o
   processo morra.

**Estado:** implementado e exercitado em bancada. Nunca foi ligado aos motores.
