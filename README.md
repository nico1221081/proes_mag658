# ROS Workspace UAGV / MAG658

Workspace do projeto de PROES: integracao de um magnetometro triaxial
Bartington Mag658 num veiculo terrestre nao tripulado (UAGV), com detecao de
anomalias magneticas em ROS 2.

**Nota de ambito:** o sensor e o robo foram desenvolvidos e ensaiados em
separado. O Mag658 nunca chegou a ser montado sobre o UAGV, por isso a cadeia
completa, do sensor ate ao movimento do robo, nunca correu com hardware real.
O estado de cada pacote esta na tabela abaixo.

## Pacotes

| Pacote | O que faz | Estado |
| --- | --- | --- |
| `mag658_driver` | Driver do sensor, em C++, mais os scripts de ensaio | Validado com o sensor |
| `mag_analysis_py` | Fundo, residual e score de anomalia | Validado com dados de campo |
| `mag_localization_py` | Presenca e direcao aproximada de um alvo | So bancada |
| `mag_navigation_py` | Comandos de movimento a partir da estimativa | So bancada |
| `mag_view_py` | Consola de operador da cadeia | So bancada |
| `uagv` | Base do robo: motores, odometria, camara, teleoperacao | Validado no robo |
| `mag658_msgs` | Mensagens da cadeia magnetica | --- |
| `uagv_msgs` | Mensagens de telemetria dos motores | --- |

"So bancada" quer dizer que o pacote compila, passa os testes de estilo e foi
exercitado com dados reproduzidos de `data/mag658_data_20260708_100817.csv`,
mas nunca esteve ligado ao sensor nem ao robo.

Cada pacote tem o seu README com mais detalhe.

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Num computador sem `lgpio` o pacote `uagv` compila na mesma, apenas sem o
executavel dos motores; aparece um aviso do CMake a dizer isso. No Raspberry
Pi, com a `lgpio` instalada, o `motor_driver` e compilado normalmente.

## Cadeia MAG658

```text
Mag658  --RS-422/USB-->  mag658_driver
                              |
                              v
                        /mag658/data          (MagData)
                              |
                              v
                         mag_analysis
                              |
                              v
                      /mag658/analysis        (AnalyzedData)
                              |
                              v
                       mag_localization  <----- /mag658/data (vetor B)
                              |
                              v
                       /mag658/target          (TargetData)
                              |
                              v
                        mag_navigation
                              |
                              v
                          /cmd_vel             (Twist)
```

Arrancar so o driver:

```bash
ros2 launch mag658_driver mag658_driver.launch.py
```

Arrancar a cadeia (driver, analise e localizacao):

```bash
ros2 launch mag658_driver mag658_pipeline.launch.py
```

O `mag_navigation` fica de fora por omissao, para arrancar a cadeia nao por o
robo em movimento. Para o incluir:

```bash
ros2 launch mag658_driver mag658_pipeline.launch.py with_navigation:=true
```

A consola corre a parte, porque precisa de um terminal interativo:

```bash
ros2 run mag_view_py mag_view_node
```

A aquisicao nao arranca sozinha. Pela consola usam-se as teclas `s` e `S`; a
mao:

```bash
ros2 service call /mag658/set_streaming std_srvs/srv/SetBool "{data: true}"
ros2 service call /mag658/set_streaming std_srvs/srv/SetBool "{data: false}"
```

## Cadeia UAGV

```text
/cmd_vel  ->  motor_driver  ->  motores + encoders  ->  /odom
                                                     -> /motor/telemetry
```

No Raspberry Pi, so a base:

```bash
ros2 launch uagv robot_base.launch.py
```

No Raspberry Pi, tudo o que corre a bordo (base, camara e ponte TCP):

```bash
ros2 launch uagv robot_bringup.launch.py
```

Do lado do operador, com a ponte TCP ja a correr no robo:

```bash
ros2 run uagv check_uagv_ros      # confirma que a ligacao esta de pe
ros2 run uagv operator_console    # teclado + vista da camara
```

## Ensaios E Dados

```bash
# campanha de frequencias: uma pasta por ponto, mais summary.csv
ros2 run mag658_driver run_mag658_freq_sweep.py --dry-run
ros2 run mag658_driver run_mag658_freq_sweep.py

# gravar /mag658/data para CSV
ros2 run mag658_driver record_mag658_csv.py --output data/ensaio.csv
```

Os resultados dos ensaios ficam em `bags/` e `data/`, fora de `src/`.
