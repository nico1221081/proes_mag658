"""
Analise simples dos dados publicados pelo sensor MAG658.

Este node subscreve /mag658/data, calcula grandezas derivadas e publica
/mag658/analysis. A ideia e comparar o campo magnetico atual com um fundo
estimado por mediana. Se a diferenca for grande comparada com o ruido normal,
o node marca uma anomalia magnetica.

Resumo do algoritmo:
  1. Recebe MagData.
  2. Calcula |B|, o modulo do campo magnetico.
  3. Guarda as ultimas amostras num buffer circular.
  4. Usa a mediana do buffer como campo de fundo.
  5. Calcula residual = valor atual - fundo.
  6. Estima o ruido com MAD.
  7. Calcula score = |residual| / sigma.
  8. Se score > threshold, publica detected=True.
"""

from collections import deque
import math

from mag658_msgs.msg import AnalyzedData, MagData
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class MagAnalysis(Node):
    def __init__(self):
        super().__init__('mag_analysis')
        self.get_logger().info('mag_analysis started')

        # Entrada: dados crus/convertidos vindos do driver C++.
        self.sub = self.create_subscription(
            MagData,
            '/mag658/data',
            self.callback,
            qos_profile_sensor_data
        )

        # Saida: resultado da analise para outros nos ou visualizacao.
        self.pub = self.create_publisher(
            AnalyzedData,
            '/mag658/analysis',
            qos_profile_sensor_data
        )

        # max_samples define o tamanho da memoria curta.
        # min_samples evita decidir com poucas amostras.
        # threshold e o limite do score para declarar anomalia.
        # short_window e a janela usada para o valor corrente.
        # Passaram a parametros ROS 2 para se poderem afinar sem recompilar.
        self.declare_parameter('max_samples', 500)
        self.declare_parameter('min_samples', 50)
        self.declare_parameter('threshold', 5.0)
        self.declare_parameter('short_window', 5)

        self.max_samples = int(self.get_parameter('max_samples').value)
        self.min_samples = int(self.get_parameter('min_samples').value)
        self.threshold = float(self.get_parameter('threshold').value)
        self.short_window = int(self.get_parameter('short_window').value)

        # Buffer circular: quando chega a max_samples, perde a amostra mais
        # antiga automaticamente.
        self.b_norm_buf = deque(maxlen=self.max_samples)

        self.last_t = None
        self.last_log_time = None

        self.was_detected = False

    def callback(self, msg: MagData):
        """Processa uma amostra MAG658 e publica a analise."""
        mx = float(msg.mag_x_microtesla)
        my = float(msg.mag_y_microtesla)
        mz = float(msg.mag_z_microtesla)

        ax = float(msg.accel_x_g)
        ay = float(msg.accel_y_g)
        az = float(msg.accel_z_g)

        temperature = float(msg.temperature_celsius)
        packet_number = int(msg.packet_number)

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Se o magnetómetro vier inválido, não há análise possível.
        if any(math.isnan(v) for v in [mx, my, mz]):
            return

        # Módulo do campo magnético.
        b_norm = math.sqrt(mx * mx + my * my + mz * mz)

        # Módulo da aceleração. Se vier inválida, fica NaN.
        if any(math.isnan(v) for v in [ax, ay, az]):
            a_norm = math.nan
        else:
            a_norm = math.sqrt(ax * ax + ay * ay + az * az)

        # Guarda a amostra no buffer.
        self.b_norm_buf.append(b_norm)

        # Calcula dt e fs.
        if self.last_t is None:
            self.last_t = t
            return

        dt = t - self.last_t
        self.last_t = t

        fs = 1.0 / dt if dt > 0 else math.nan

        # Só começa a análise depois de ter amostras suficientes.
        if len(self.b_norm_buf) < self.min_samples:
            return

        b_arr = np.array(self.b_norm_buf, dtype=float)

        # Estimativa do campo de fundo.
        background = float(np.median(b_arr))

        current = float(np.median(b_arr[-self.short_window:]))

        # Diferença entre a amostra atual e o fundo.
        residual = current - background

        # Estimativa robusta do ruido usando MAD:
        # MAD = median(|x - median(x)|). O fator 1.4826 aproxima sigma
        # quando o ruido se parece com uma distribuicao normal.
        mad = float(np.median(np.abs(b_arr - background)))
        sigma = 1.4826 * mad

        # Score normalizado: quantas "unidades de ruido" o valor atual se
        # afastou do fundo.
        if sigma < 1e-6:
            score = 0.0
        else:
            score = abs(residual) / sigma

        detected = score > self.threshold

        # Log limitado a 1 vez por segundo.
        now = self.get_clock().now().nanoseconds * 1e-9

        if self.last_log_time is None or now - self.last_log_time > 1.0:
            self.last_log_time = now

            self.get_logger().info(
                f'|B|={b_norm:.3f} uT '
                f'|a|={a_norm:.3f} g '
                f'current={current:.3f} uT '
                f'bg={background:.3f} uT '
                f'res={residual:.3f} uT '
                f'sigma={sigma:.4f} '
                f'score={score:.2f} '
                f'detected={detected} '
                f'dt={dt:.3f}s '
                f'fs={fs:.2f}Hz '
                f'packet={packet_number} '
                f'temp={temperature:.2f}'
            )

        if detected and not self.was_detected:
            self.get_logger().warn(
                f'Magnetic anomaly START: score={score:.2f}, residual={residual:.3f} uT'
            )

        elif not detected and self.was_detected:
            self.get_logger().info('Magnetic anomaly END')

        self.was_detected = detected

        # Mensagem final publicada no topico /mag658/analysis.
        out_msg = AnalyzedData()
        out_msg.header = msg.header
        out_msg.packet_number = packet_number
        out_msg.temperature = temperature
        out_msg.b_norm = b_norm
        out_msg.a_norm = a_norm
        out_msg.current = current
        out_msg.background = background
        out_msg.residual = residual
        out_msg.sigma = sigma
        out_msg.score = score
        out_msg.detected = detected
        out_msg.dt = dt
        out_msg.fs = fs
        self.pub.publish(out_msg)


def main():
    """Entry point instalado pelo setup.py como mag_analysis_node."""
    rclpy.init()
    node = MagAnalysis()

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
