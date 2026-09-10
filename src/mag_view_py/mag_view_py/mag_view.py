"""
Consola de operador da cadeia MAG658.

Junta num sitio so as duas coisas que faziam falta durante os ensaios:
ver o que a cadeia esta a fazer e conseguir mexer nela sem escrever
"ros2 service call" tres vezes seguidas.

Mostra:
  - estado da analise (|B|, fundo, residual, sigma, score, fs);
  - estado da localizacao (alvo, direcao, confianca, resumo do evento);
  - ultimo comando enviado ao robo.

Teclas:
  s / S  liga / desliga a aquisicao   (/mag658/set_streaming)
  d / D  liga / desliga a detecao     (/mag658/set_detection)
  p      trava o movimento            (/uagv/stop_motion, data=true)
  r      liberta o movimento          (/uagv/stop_motion, data=false)
  q      sai

A consola trabalha em modo cbreak, como o keyboard_teleop do pacote
uagv, e redesenha o ecra a 5 Hz. Os pedidos de servico sao assincronos
para o teclado nao ficar preso quando um node esta em baixo.

Nota: este node ainda nao foi validado com a cadeia completa a correr.
"""

import math
import select
import sys
import termios
import tty

from geometry_msgs.msg import Twist
from mag658_msgs.msg import AnalyzedData, TargetData
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool


HELP = """
Consola MAG658

  s / S : ligar / desligar aquisicao
  d / D : ligar / desligar detecao
  p     : travar movimento
  r     : libertar movimento
  q     : sair
"""


class MagView(Node):
    """Node ROS 2 que mostra o estado da cadeia e chama os servicos."""

    def __init__(self):
        super().__init__('mag_view')

        self.declare_parameter('refresh_hz', 5.0)
        self.declare_parameter('service_timeout_s', 2.0)

        self.refresh_period = 1.0 / float(self.get_parameter('refresh_hz').value)
        self.service_timeout = float(self.get_parameter('service_timeout_s').value)

        self.create_subscription(
            AnalyzedData, '/mag658/analysis', self.on_analysis, qos_profile_sensor_data)
        self.create_subscription(
            TargetData, '/mag658/target', self.on_target, qos_profile_sensor_data)
        self.create_subscription(
            Twist, '/cmd_vel', self.on_cmd_vel, 10)

        self.cli_streaming = self.create_client(SetBool, '/mag658/set_streaming')
        self.cli_detection = self.create_client(SetBool, '/mag658/set_detection')
        self.cli_stop = self.create_client(SetBool, '/uagv/stop_motion')

        # Ultima mensagem de cada topico. O ecra e desenhado a partir daqui,
        # e nao no callback, para nao redesenhar a cada mensagem recebida.
        self.analysis = None
        self.target = None
        self.cmd_vel = None

        # Linha de estado e pedidos de servico ainda por responder.
        self.status_line = 'pronto'
        self.pending = []

    # -----------------------------------------------------------------
    # Subscricoes
    # -----------------------------------------------------------------
    def on_analysis(self, msg):
        """Guarda o ultimo AnalyzedData."""
        self.analysis = msg

    def on_target(self, msg):
        """Guarda o ultimo TargetData."""
        self.target = msg

    def on_cmd_vel(self, msg):
        """Guarda o ultimo comando publicado no robo."""
        self.cmd_vel = msg

    # -----------------------------------------------------------------
    # Servicos
    # -----------------------------------------------------------------
    def call(self, client, name, value):
        """Envia um pedido SetBool sem bloquear o ciclo do teclado."""
        # Verificar antes de chamar: se o node estiver em baixo, e melhor
        # dizer isso do que ficar com um pedido pendente para sempre.
        if not client.service_is_ready():
            self.status_line = f'{name}: servico indisponivel'
            return

        request = SetBool.Request()
        request.data = value

        # Assincrono de proposito: com uma chamada bloqueante, uma tecla
        # carregada com um node em baixo deixava a consola presa.
        future = client.call_async(request)
        self.pending.append((name, future))
        self.status_line = f'{name}: pedido enviado ({value})'

    def collect_responses(self):
        """Le as respostas que ja chegaram."""
        still_pending = []

        for name, future in self.pending:
            if not future.done():
                still_pending.append((name, future))
                continue

            try:
                response = future.result()
                self.status_line = f'{name}: {response.message}'
            except Exception as exc:  # noqa: BLE001 - queremos mostrar qualquer falha
                self.status_line = f'{name}: falhou ({exc})'

        self.pending = still_pending

    def handle_key(self, key):
        """Traduz uma tecla numa chamada de servico."""
        if key == 's':
            self.call(self.cli_streaming, 'aquisicao', True)
        elif key == 'S':
            self.call(self.cli_streaming, 'aquisicao', False)
        elif key == 'd':
            self.call(self.cli_detection, 'detecao', True)
        elif key == 'D':
            self.call(self.cli_detection, 'detecao', False)
        elif key == 'p':
            self.call(self.cli_stop, 'movimento', True)
        elif key == 'r':
            self.call(self.cli_stop, 'movimento', False)

    # -----------------------------------------------------------------
    # Ecra
    # -----------------------------------------------------------------
    def render(self):
        """Escreve o ecra completo, do principio."""
        # \x1b[H leva o cursor ao canto e \x1b[2J limpa o ecra. Redesenhar
        # tudo e mais simples do que andar a apagar linhas uma a uma.
        lines = ['\x1b[H\x1b[2J', 'Consola MAG658', '=' * 62, '']
        lines += self.analysis_lines()
        lines.append('')
        lines += self.target_lines()
        lines.append('')
        lines += self.motion_lines()
        lines += ['', '-' * 62, HELP.strip(), '', f'>> {self.status_line}']

        # \r\n e nao so \n: em modo cbreak o terminal nao faz o retorno de
        # carro sozinho, e sem o \r as linhas saem em escada.
        sys.stdout.write('\r\n'.join(lines) + '\r\n')
        sys.stdout.flush()

    def analysis_lines(self):
        """Bloco da analise magnetica."""
        if self.analysis is None:
            return ['ANALISE   sem dados em /mag658/analysis']

        a = self.analysis
        marca = 'ANOMALIA' if a.detected else '--'

        return [
            'ANALISE',
            f'  |B| {a.b_norm:9.3f} uT     fundo {a.background:9.3f} uT',
            f'  res {a.residual:+9.3f} uT     sigma {a.sigma:9.4f} uT',
            f'  score {a.score:7.2f}          {marca}',
            f'  fs {a.fs:8.2f} Hz        pacote {a.packet_number}',
        ]

    def target_lines(self):
        """Bloco da localizacao."""
        if self.target is None:
            return ['ALVO      sem dados em /mag658/target']

        t = self.target
        estado = 'ALVO PRESENTE' if t.target_present else 'sem alvo'
        deteccao = 'ativa' if t.detection_enabled else 'desativada'

        if math.isnan(t.bearing_rad):
            direcao = '   ---'
        else:
            direcao = f'{math.degrees(t.bearing_rad):+6.1f} graus'

        return [
            f'ALVO      detecao {deteccao}',
            f'  {estado}   direcao {direcao}   confianca {t.confidence:.2f}',
            f'  anomalia ({t.anomaly_x:+.3f}, {t.anomaly_y:+.3f}, {t.anomaly_z:+.3f}) uT'
            f'   |dB| {t.anomaly_norm:.3f} uT',
            f'  evento #{t.event_id}  {t.sample_count} amostras  {t.duration_s:5.1f} s'
            f'  score maximo {t.peak_score:.2f}',
        ]

    def motion_lines(self):
        """Bloco do comando enviado ao robo."""
        if self.cmd_vel is None:
            return ['MOVIMENTO sem comandos em /cmd_vel']

        c = self.cmd_vel

        return [
            'MOVIMENTO',
            f'  linear {c.linear.x:+.3f} m/s   angular {c.angular.z:+.3f} rad/s',
        ]


def get_key(timeout=0.05):
    """Le uma tecla se houver alguma, sem bloquear."""
    ready, _, _ = select.select([sys.stdin], [], [], timeout)

    if ready:
        return sys.stdin.read(1)

    return None


def main():
    """Entry point instalado pelo setup.py como mag_view_node."""
    rclpy.init()
    node = MagView()
    old_settings = termios.tcgetattr(sys.stdin)
    last_render = 0.0

    try:
        tty.setcbreak(sys.stdin.fileno())

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            node.collect_responses()

            key = get_key()

            if key in ('q', '\x03'):
                break

            if key is not None:
                node.handle_key(key)

            # O ecra e redesenhado a ritmo fixo, independentemente das
            # mensagens que chegam: a 8 Hz de dados, redesenhar a cada uma
            # dava um ecra a piscar.
            now = node.get_clock().now().nanoseconds * 1e-9

            if now - last_render >= node.refresh_period:
                node.render()
                last_render = now

    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
