# UAGV

Este pacote contem os nodes ROS 2 da base do robo:

- driver dos motores;
- odometria por encoders;
- telemetria dos motores;
- teleoperacao por teclado;
- bridge TCP para operador remoto;
- visualizacao da camera.

## Ficheiros Principais

- `src/motor_driver/src/motor_driver.cpp`: node ROS 2 dos motores.
- `src/motor_driver/src/motor_hw.c`: camada baixa de GPIO/PWM/encoders.
- `src/motor_driver/include/motor_driver/motor_hw.h`: interface entre C++ e C.
- `scripts/keyboard_teleop.py`: envia comandos `/cmd_vel` pelo teclado.
- `scripts/robot_tcp_bridge.py`: bridge TCP para comandos, camera e telemetria.
- `scripts/operator_console.py`: consola remota do operador.
- `config/uagv.yaml`: parametros do robo.

## Topicos

Subscreve:

- `/cmd_vel`: `geometry_msgs/msg/Twist`

Publica:

- `/odom`: `nav_msgs/msg/Odometry`
- `/motor/telemetry`: `uagv_msgs/msg/MotorTelemetry`

## Odometria

O driver usa os encoders das duas rodas para calcular:

- `x_m`: posicao em x no chao;
- `y_m`: posicao em y no chao;
- `yaw_rad`: orientacao do robo vista de cima;
- velocidade linear;
- velocidade angular.

Os encoders nao medem altura, roll ou pitch. Para isso seria preciso outro
sensor, como uma IMU.

## Separacao Entre motor_driver.cpp E motor_hw.c

`motor_driver.cpp` contem a parte ROS:

- parametros;
- subscriber `/cmd_vel`;
- timer de controlo;
- odometria;
- publishers `/odom` e `/motor/telemetry`.

`motor_hw.c` contem a parte fisica:

- abrir GPIO;
- reservar pinos;
- configurar PWM;
- contar ticks dos encoders;
- aplicar PWM aos motores.

Esta separacao torna o codigo mais facil de ler e de alterar.

## Executar

No Raspberry Pi:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch uagv robot_base.launch.py
```

Para testar a bridge completa:

```bash
ros2 launch uagv robot_bringup.launch.py
```

## Parametros Importantes

- `wheel_radius_m`: raio da roda.
- `wheel_base_m`: distancia entre rodas.
- `ticks_per_revolution`: ticks por volta da roda/encoder.
- `kp`, `ki`, `kd`: ganhos do PID.
- `max_pwm`: limite maximo de PWM.
- `cmd_timeout_s`: tempo maximo sem comandos antes de parar.
- `left_encoder_sign` e `right_encoder_sign`: invertem sentido dos encoders.
- `publish_tf`: se publica TF `odom -> base_link`.
