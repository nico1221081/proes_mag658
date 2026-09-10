# MAG658 Driver

Este pacote contem o driver ROS 2 do sensor MAG658.

## Ficheiros Principais

- `src/mag658_node.cpp`: driver principal do sensor.
- `src/mag658_coms_analysis.cpp`: variante do driver com diagnosticos de comunicacao.
- `scripts/run_mag658_freq_sweep.py`: campanha automatica de varias frequencias de aquisicao.
- `scripts/record_mag658_csv.py`: grava `/mag658/data` num CSV, para analise fora do ROS.
- `config/mag658_driver.yaml`: parametros do sensor.
- `launch/mag658_driver.launch.py`: launch do driver principal.
- `launch/mag658_pipeline.launch.py`: launch da cadeia (driver, analise e localizacao).

Os dois executaveis usam o mesmo nome de node e a mesma porta serie, por isso
**nunca podem correr ao mesmo tempo**. Em funcionamento normal usa-se o
`mag658_node`; o `mag658_coms_analysis` so entra nas campanhas de ensaio.

## Topicos

Publicado:

- `/mag658/data`: `mag658_msgs/msg/MagData`
- `/mag658/comm_diagnostics`: `mag658_msgs/msg/CommDiagnostics`, apenas no executavel `mag658_coms_analysis`

Servico:

- `/mag658/set_streaming`: `std_srvs/srv/SetBool`

## Ligacao Fisica

O Mag658 comunica em **RS-422**, um padrao serie diferencial a quatro fios, e
nao numa porta serie do tipo RS-232. Entre o sensor e o computador ha um
conversor RS-422 para USB, e e esse conversor que o Linux mostra como porta
serie em `/dev/serial/by-id/`. Do lado do codigo abre-se um dispositivo serie
normal com `termios`; a parte diferencial fica toda no conversor.

Isto interessa a quem quiser repetir a montagem: ligar o sensor diretamente a
uma UART de 3,3 V de um microcontrolador nao funciona sem o transcetor certo.

## Porque Um Driver De Raiz

O fabricante fornece uma aplicacao de exemplo, mas e para Windows, e o sistema
de trabalho era Linux, que e onde corre o ROS 2. O proprio manual diz que se
espera que o utilizador escreva o seu proprio software e remete os detalhes
para o documento de protocolo (DP2778C).

## Como Funciona

O protocolo e binario e cada trama vem delimitada por marcadores:

```text
DLE STX  payload + checksum  DLE ETX
```

`DLE` e `0x10`, `STX` e `0x02` e `ETX` e `0x03`. Como o valor `0x10` tambem
pode aparecer no meio dos dados, o protocolo escreve-o duas vezes seguidas
quando isso acontece (*byte-stuffing*); o driver desfaz essa duplicacao a
medida que le. Basta enganar-se aqui para a trama seguinte ficar desalinhada e
todas as posteriores falharem o checksum.

O driver tem duas threads:

- `read_loop`: le bytes da porta serie e junta pacotes completos.
- `processing_loop`: valida checksum, interpreta comandos e publica mensagens ROS.

Esta separacao reduz o risco de perder bytes enquanto o node esta a processar
ou a publicar mensagens.

## Executar

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch mag658_driver mag658_driver.launch.py
```

Depois de arrancar, ligar streaming:

```bash
ros2 service call /mag658/set_streaming std_srvs/srv/SetBool "{data: true}"
```

Parar streaming:

```bash
ros2 service call /mag658/set_streaming std_srvs/srv/SetBool "{data: false}"
```

## Parametros Importantes

- `port`: porta serie do conversor RS-422/USB.
- `baudrate`: 115200. O sensor suporta 460800 e 921600, mas mudar de taxa
  obriga a negociar com o `BRD_SET_BAUD`, que o driver ainda nao faz.
- `auto_start`: se deve comecar streaming automaticamente.
- `scan_data_type`: `1` magnetometro, `2` acelerometro, `3` ambos.
- `scan_time_delay`: tempo entre leituras, em milissegundos.
- `scan_repeat_count`: numero de leituras; `16777215` significa continuo.

Atencao ao `scan_time_delay`: e a pausa *entre* aquisicoes, nao o periodo de
amostragem. O sensor acrescenta a isso o tempo da propria medicao, cerca de
20 ms nas condicoes ensaiadas, por isso com 100 ms saem cerca de 8,4 amostras
por segundo e nao 10.

## Campanha De Ensaios

```bash
# ver o plano sem tocar em nada
ros2 run mag658_driver run_mag658_freq_sweep.py --dry-run

# correr a campanha completa
ros2 run mag658_driver run_mag658_freq_sweep.py
```

Para cada ponto de configuracao o script arranca o `mag658_coms_analysis`,
grava um rosbag, liga e desliga a aquisicao e avalia os contadores. Escreve
uma pasta por ponto, mais um `summary.csv` e um `summary.json` com a campanha
toda.
