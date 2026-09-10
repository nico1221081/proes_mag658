# mag_navigation_py

Comandos de movimento a partir da estimativa de alvo magnetico.

## Topicos

Subscreve:

- `/mag658/target`: `mag658_msgs/msg/TargetData`

Publica:

- `/cmd_vel`: `geometry_msgs/msg/Twist`

Servico:

- `/uagv/stop_motion`: `std_srvs/srv/SetBool` (`true` trava, `false` liberta)

## Como Funciona

Enquanto houver alvo, roda para alinhar com a direcao estimada; depois
de alinhado, avanca devagar.

```text
|bearing| >  align_tolerance  -> so roda
|bearing| <= align_tolerance  -> roda pouco e avanca
```

Sem alvo, publica zeros.

## Seguranca

Tres travoes independentes:

1. `/uagv/stop_motion`, que fica travado ate ser libertado;
2. `target_timeout_s`, para o caso de o `mag_localization` parar;
3. `cmd_timeout_s` do `motor_driver`, que corta os motores 0.5 s depois
   do ultimo `/cmd_vel`. Este ultimo esta fora deste node.

## Parametros

- `max_linear_m_s` (0.06), `max_angular_rad_s` (0.6)
- `angular_gain` (0.8), `align_tolerance_rad` (0.35)
- `min_confidence` (0.2), `target_timeout_s` (1.0), `publish_hz` (10.0)

## Estado

Implementado e a compilar. **Ainda nao validado no robo.**
