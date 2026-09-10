# UAGV Msgs

Mensagens de telemetria do robo. So define interfaces, nao tem codigo.

## Mensagens

### `MotorTelemetry`

Publicada pelo `motor_driver` em `/motor/telemetry`, uma por ciclo de
controlo. E mais completa do que a `/odom` de proposito: alem da pose
estimada, leva o que o controlador esta a fazer por dentro.

Isso inclui o tempo do ciclo, a idade do ultimo `/cmd_vel` recebido e um
flag que diz se o comando ja expirou. Este ultimo e util para perceber, a
posteriori, se o robo parou por ordem do operador ou porque ficou sem
comandos.

Alem disso leva a velocidade e aceleracao medidas e pedidas, e um bloco
`WheelTelemetry` por roda.

### `WheelTelemetry`

O estado de uma roda: ticks acumulados do encoder e ticks desde a ultima
amostra, velocidades e aceleracoes medidas e pedidas, e a saida do
controlador (PWM aplicado, erro do PID e se o PWM saturou).

O flag `pwm_saturated` e o mais util na pratica: quando fica a true durante
muito tempo, o controlador esta a pedir mais do que o motor consegue dar, e
nao vale a pena procurar o problema nos ganhos.
