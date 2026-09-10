"""
Estimativa de presenca e direcao aproximada de um alvo magnetico.

Este node fica a jusante do mag_analysis. O mag_analysis diz, amostra a
amostra, se o modulo do campo se afastou do fundo. Isso chega para dizer
"aconteceu alguma coisa", mas nao diz de que lado. Para ter direcao e
preciso o vetor, por isso este node subscreve tambem os dados crus.

O que faz:
  1. Mantem um fundo por eixo (mediana movel de Bx, By, Bz).
  2. Calcula o vetor de anomalia, dB = B_atual - B_fundo.
  3. Usa o score do mag_analysis para decidir se ha alvo, mas com
     histerese e duracao minima, ao contrario do mag_analysis.
  4. Publica TargetData com o vetor, a direcao horizontal e um resumo
     do evento em curso.

A histerese existe por causa do que se viu nos dados de 08/07: com o
sensor parado, o sigma robusto anda nos 0.06 uT, e qualquer oscilacao de
0.06 uT chega para passar o limiar de 5.0 do mag_analysis. Exigir que o
score entre acima de enter_threshold, so saia abaixo de exit_threshold e
que o evento dure pelo menos min_event_samples corta a maior parte
desses disparos curtos.

A direcao publicada e atan2(dBy, dBx) no referencial do sensor. E uma
aproximacao grosseira: o campo de um dipolo nao aponta para a fonte,
excepto em casos particulares. Serve para dar um sentido de rotacao ao
mag_navigation, nao para localizar o alvo.

Nota: este node ainda nao foi validado com o sensor ligado.
"""

from collections import deque
import math

from mag658_msgs.msg import AnalyzedData, MagData, TargetData
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool


class MagLocalization(Node):
    """Node ROS 2 que transforma a analise magnetica numa estimativa de alvo."""

    def __init__(self):
        super().__init__('mag_localization')

        self.declare_parameter('background_samples', 500)
        self.declare_parameter('short_window', 5)
        self.declare_parameter('enter_threshold', 6.0)
        self.declare_parameter('exit_threshold', 3.0)
        self.declare_parameter('min_event_samples', 3)
        self.declare_parameter('min_residual_microtesla', 0.2)
        self.declare_parameter('detection_enabled_at_start', False)

        self.background_samples = int(self.get_parameter('background_samples').value)
        self.short_window = int(self.get_parameter('short_window').value)
        self.enter_threshold = float(self.get_parameter('enter_threshold').value)
        self.exit_threshold = float(self.get_parameter('exit_threshold').value)
        self.min_event_samples = int(self.get_parameter('min_event_samples').value)
        self.min_residual = float(self.get_parameter('min_residual_microtesla').value)
        self.detection_enabled = bool(
            self.get_parameter('detection_enabled_at_start').value)

        # Histerese ao contrario nao faz sentido e daria eventos a piscar.
        if self.exit_threshold > self.enter_threshold:
            self.get_logger().warn(
                'exit_threshold acima de enter_threshold. A usar o mesmo valor nos dois.'
            )
            self.exit_threshold = self.enter_threshold

        # Vetor cru, para calcular o fundo por eixo.
        self.sub_data = self.create_subscription(
            MagData,
            '/mag658/data',
            self.on_mag_data,
            qos_profile_sensor_data
        )

        # Resultado da analise, que traz o score e o residual do modulo.
        self.sub_analysis = self.create_subscription(
            AnalyzedData,
            '/mag658/analysis',
            self.on_analysis,
            qos_profile_sensor_data
        )

        self.pub = self.create_publisher(
            TargetData,
            '/mag658/target',
            qos_profile_sensor_data
        )

        self.srv = self.create_service(
            SetBool,
            '/mag658/set_detection',
            self.on_set_detection
        )

        # Um buffer por eixo. Ao contrario do mag_analysis, que so guarda o
        # modulo, aqui e preciso o vetor para poder estimar direcao.
        n = self.background_samples
        self.bx_buf = deque(maxlen=n)
        self.by_buf = deque(maxlen=n)
        self.bz_buf = deque(maxlen=n)

        # Cache das ultimas amostras cruas, indexada pelo packet_number, para
        # emparelhar cada AnalyzedData com o vetor que lhe deu origem.
        self.vector_cache = deque(maxlen=64)

        # Estado do evento em curso.
        self.target_present = False
        self.event_id = 0
        self.event_start_t = None
        self.event_samples = 0
        self.peak_score = 0.0
        self.peak_residual = 0.0
        self.peak_bearing = math.nan
        self.pending_samples = 0

        estado = 'ativa' if self.detection_enabled else 'inativa'

        self.get_logger().info(
            f'mag_localization pronto. Detecao {estado}, '
            f'entrada em {self.enter_threshold:.1f}, saida em {self.exit_threshold:.1f}.'
        )

    # -----------------------------------------------------------------
    # Servico
    # -----------------------------------------------------------------
    def on_set_detection(self, request, response):
        """Liga ou desliga a decisao de alvo, sem parar o calculo do fundo."""
        self.detection_enabled = bool(request.data)

        if not self.detection_enabled and self.target_present:
            self.close_event('detecao desligada')

        response.success = True
        response.message = (
            'Detecao ativa.' if self.detection_enabled else 'Detecao desativada.'
        )
        self.get_logger().info(response.message)
        return response

    # -----------------------------------------------------------------
    # Dados crus
    # -----------------------------------------------------------------
    def on_mag_data(self, msg: MagData):
        """Guarda o vetor e atualiza o fundo por eixo."""
        bx = float(msg.mag_x_microtesla)
        by = float(msg.mag_y_microtesla)
        bz = float(msg.mag_z_microtesla)

        if any(math.isnan(v) for v in (bx, by, bz)):
            return

        self.bx_buf.append(bx)
        self.by_buf.append(by)
        self.bz_buf.append(bz)
        self.vector_cache.append((int(msg.packet_number), bx, by, bz))

    def lookup_vector(self, packet_number):
        """Devolve o vetor cru da amostra pedida, ou o mais recente."""
        # Procura de tras para a frente: a amostra que se quer e quase sempre
        # das ultimas, porque a analise vem logo a seguir aos dados crus.
        for pkt, bx, by, bz in reversed(self.vector_cache):
            if pkt == packet_number:
                return bx, by, bz

        # Se o packet_number nao aparecer, usa-se a amostra mais recente. E
        # uma aproximacao, mas melhor do que descartar o resultado.
        if self.vector_cache:
            _, bx, by, bz = self.vector_cache[-1]
            return bx, by, bz

        return None

    def anomaly_vector(self, vector):
        """Diferenca entre o vetor atual e a mediana por eixo da janela."""
        if len(self.bx_buf) < self.short_window:
            return None

        bx, by, bz = vector
        background = (
            float(np.median(self.bx_buf)),
            float(np.median(self.by_buf)),
            float(np.median(self.bz_buf)),
        )

        return bx - background[0], by - background[1], bz - background[2]

    # -----------------------------------------------------------------
    # Analise
    # -----------------------------------------------------------------
    def on_analysis(self, msg: AnalyzedData):
        """Aplica histerese ao score e publica a estimativa de alvo."""
        vector = self.lookup_vector(int(msg.packet_number))

        if vector is None:
            return

        anomaly = self.anomaly_vector(vector)

        if anomaly is None:
            return

        ax, ay, az = anomaly
        anomaly_norm = math.sqrt(ax * ax + ay * ay + az * az)

        # A direcao so faz sentido com alvo confirmado; sem ele vai NaN, para
        # o mag_navigation saber que nao ha nada para seguir.

        score = float(msg.score)
        residual = float(msg.residual)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        self.update_event(score, residual, ax, ay, t)

        out = TargetData()
        out.header = msg.header
        out.packet_number = msg.packet_number
        out.detection_enabled = self.detection_enabled
        out.target_present = self.target_present
        out.score = score
        out.residual = residual
        out.anomaly_x = ax
        out.anomaly_y = ay
        out.anomaly_z = az
        out.anomaly_norm = anomaly_norm
        out.bearing_rad = math.atan2(ay, ax) if self.target_present else math.nan
        out.confidence = self.confidence_from(score) if self.target_present else 0.0
        out.event_id = self.event_id
        out.sample_count = self.event_samples
        out.duration_s = (
            t - self.event_start_t if self.event_start_t is not None else 0.0
        )
        out.peak_score = self.peak_score
        out.peak_residual = self.peak_residual
        out.peak_bearing_rad = self.peak_bearing
        self.pub.publish(out)

    def update_event(self, score, residual, ax, ay, t):
        """Maquina de estados do evento: entrada com confirmacao, saida com histerese."""
        if not self.detection_enabled:
            if self.target_present:
                self.close_event('detecao desligada')
            self.pending_samples = 0
            return

        # Duas condicoes em vez de uma: o score diz que o desvio e grande
        # para o ruido atual, o residual minimo garante que e grande em
        # absoluto. Sozinho, o score dispara em ambientes muito silenciosos.
        strong = score > self.enter_threshold and abs(residual) >= self.min_residual

        if not self.target_present:
            self.pending_samples = self.pending_samples + 1 if strong else 0

            # Exigir varias amostras seguidas antes de abrir o evento corta
            # os disparos de uma amostra so.
            if self.pending_samples >= self.min_event_samples:
                self.open_event(t)
            else:
                return

        # A partir daqui o evento esta aberto.
        self.event_samples += 1

        if score > self.peak_score:
            self.peak_score = score
            self.peak_residual = residual
            self.peak_bearing = math.atan2(ay, ax)

        # Sai-se por um limiar mais baixo do que aquele por que se entrou:
        # e isso que evita abrir e fechar o mesmo evento em cima do limiar.
        if score < self.exit_threshold:
            self.close_event(f'score abaixo de {self.exit_threshold:.1f}')

    def open_event(self, t):
        """Marca o inicio de um evento confirmado."""
        self.target_present = True
        self.event_id += 1
        self.event_start_t = t
        self.event_samples = 0
        self.peak_score = 0.0
        self.peak_residual = 0.0
        self.peak_bearing = math.nan
        self.pending_samples = 0

        self.get_logger().warn(f'Alvo magnetico #{self.event_id}: inicio.')

    def close_event(self, reason):
        """Fecha o evento e deixa o resumo no log."""
        self.target_present = False
        self.pending_samples = 0

        self.get_logger().info(
            f'Alvo magnetico #{self.event_id}: fim ({reason}). '
            f'{self.event_samples} amostras, score maximo {self.peak_score:.2f}, '
            f'residual no pico {self.peak_residual:+.3f} uT.'
        )

    def confidence_from(self, score):
        """Mapa monotono de score para 0..1. Nao e uma probabilidade."""
        if score <= self.enter_threshold:
            return 0.0

        return min(1.0, (score - self.enter_threshold) / (2.0 * self.enter_threshold))


def main():
    """Entry point instalado pelo setup.py como mag_localization_node."""
    rclpy.init()
    node = MagLocalization()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
