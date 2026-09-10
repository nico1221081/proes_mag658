# mag_view_py

Consola de operador da cadeia MAG658.

## Topicos

Subscreve `/mag658/analysis`, `/mag658/target` e `/cmd_vel`.

Chama `/mag658/set_streaming`, `/mag658/set_detection` e
`/uagv/stop_motion`, todos `std_srvs/srv/SetBool`.

## Teclas

```text
s / S  ligar / desligar aquisicao
d / D  ligar / desligar detecao
p      travar movimento
r      libertar movimento
q      sair
```

## Executar

```bash
ros2 run mag_view_py mag_view_node
```

Precisa de um terminal interativo: usa modo cbreak, como o
`keyboard_teleop` do pacote `uagv`. Os pedidos de servico sao
assincronos, para o teclado nao ficar preso quando um node esta em
baixo.

## Estado

Implementado e a compilar. **Ainda nao validado com a cadeia completa.**
