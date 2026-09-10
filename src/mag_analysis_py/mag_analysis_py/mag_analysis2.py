"""
Variante da analise MAG658 com seguimento de eventos magneticos.

Este node usa a mesma ideia base de mag_analysis.py:
  - recebe /mag658/data;
  - calcula o modulo do campo magnetico |B|;
  - estima um fundo magnetico com a mediana;
  - calcula residual, sigma e score;
  - considera anomalia quando score passa o threshold.

A diferenca e que esta versao guarda estado de cada evento:
  - quando o evento comeca;
  - quantas amostras durou;
  - qual foi o maior score;
  - qual foi o maior residual.

E uma variante util para logs de ensaio, mesmo nao publicando AnalyzedData.
"""

from collections import deque
import math

from mag658_msgs.msg import MagData
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class MagAnalysis(Node):
    """Node ROS 2 que deteta e resume eventos magneticos."""

    # ---------------------------------------------------------------------
    # Constructor
    # ---------------------------------------------------------------------
    def __init__(self):
        super().__init__('mag_analysis')
        self.get_logger().info('mag_analysis started')

        # Entrada: dados convertidos pelo driver MAG658.
        self.sub = self.create_subscription(
            MagData,
            '/mag658/data',
            self.callback,
            qos_profile_sensor_data
        )

        # Parametros internos da analise.
        self.max_samples = 500
        self.min_samples = 50
        self.threshold = 5.0

        # Buffers circulares usados para estimar fundo e ruido.
        self.t_buf = deque(maxlen=self.max_samples)
        self.b_norm_buf = deque(maxlen=self.max_samples)
        self.a_norm_buf = deque(maxlen=self.max_samples)

        self.last_t = None
        self.last_log_time = None
        self.short_window = 5

        # Estado do evento magnetico atualmente ativo.
        self.event_active = False
        self.event_id = 0
        self.event_start_t = None
        self.event_end_t = None
        self.event_peak_score = 0.0
        self.event_peak_abs_residual = 0.0
        self.event_peak_residual = 0.0
        self.event_sample_count = 0

    # ---------------------------------------------------------------------
    # Callback principal
    # ---------------------------------------------------------------------
    def callback(self, msg: MagData):
        """Recebe uma amostra, calcula score e atualiza o estado do evento."""
        mx = float(msg.mag_x_microtesla)
        my = float(msg.mag_y_microtesla)
        mz = float(msg.mag_z_microtesla)

        ax = float(msg.accel_x_g)
        ay = float(msg.accel_y_g)
        az = float(msg.accel_z_g)

        temperature = float(msg.temperature_celsius)
        packet_number = int(msg.packet_number)

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Se o magnetometro vier invalido, nao ha analise possivel.
        if any(math.isnan(v) for v in [mx, my, mz]):
            return

        # Modulo do campo magnetico.
        b_norm = math.sqrt(mx * mx + my * my + mz * mz)

        # Modulo da aceleracao. Se vier invalida, fica NaN.
        if any(math.isnan(v) for v in [ax, ay, az]):
            a_norm = math.nan
        else:
            a_norm = math.sqrt(ax * ax + ay * ay + az * az)

        # Guarda amostra nos buffers circulares.
        self.t_buf.append(t)
        self.b_norm_buf.append(b_norm)
        self.a_norm_buf.append(a_norm)

        if self.last_t is None:
            self.last_t = t
            return

        dt = t - self.last_t
        self.last_t = t
        fs = 1.0 / dt if dt > 0 else math.nan

        if len(self.b_norm_buf) < self.min_samples:
            return

        b_arr = np.array(self.b_norm_buf, dtype=float)

        # Mediana como estimativa robusta do campo de fundo.
        background = float(np.median(b_arr))
        current = float(np.median(b_arr[-self.short_window:]))
        residual = current - background

        # MAD estima o ruido sem ser demasiado afetado por picos.
        mad = float(np.median(np.abs(b_arr - background)))
        sigma = 1.4826 * mad

        if sigma < 1e-6:
            score = 0.0
        else:
            score = abs(residual) / sigma

        detected = score > self.threshold

        # Log de estado limitado para nao encher a consola.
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

        self.update_event_state(detected, t, score, residual)

    # ---------------------------------------------------------------------
    # Estado dos eventos
    # ---------------------------------------------------------------------
    def update_event_state(self, detected, t, score, residual):
        """Mantem o resumo do evento magnetico atual."""
        if detected and not self.event_active:
            self.event_active = True
            self.event_id += 1
            self.event_start_t = t
            self.event_peak_score = score
            self.event_peak_abs_residual = abs(residual)
            self.event_peak_residual = residual
            self.event_sample_count = 1

            self.get_logger().warn(
                f'Magnetic anomaly START: event_id={self.event_id}, '
                f'score={score:.2f}, residual={residual:.3f} uT'
            )
        elif detected and self.event_active:
            self.event_sample_count += 1

            if score > self.event_peak_score:
                self.event_peak_score = score
                self.get_logger().info(
                    f'Magnetic anomaly peak score: {score:.2f}'
                )

            if abs(residual) > self.event_peak_abs_residual:
                self.event_peak_abs_residual = abs(residual)
                self.event_peak_residual = residual
                self.get_logger().info(
                    f'Magnetic anomaly peak residual: {residual:.3f} uT'
                )

        elif not detected and self.event_active:
            self.event_active = False
            self.event_end_t = t

            duration = self.event_end_t - self.event_start_t

            self.get_logger().warn(
                f'Magnetic anomaly END id={self.event_id} '
                f'duration={duration:.2f}s '
                f'samples={self.event_sample_count} '
                f'peak_score={self.event_peak_score:.2f} '
                f'peak_residual={self.event_peak_residual:.3f} uT'
            )


def main():
    """Entry point instalado pelo setup.py como mag_analysis_node2."""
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
