"""
Variante experimental que analisa os tres eixos magneticos separadamente.

Ao contrario de mag_analysis.py, que usa o modulo |B|, esta versao calcula
fundo, residual, sigma e score para cada eixo:
  - mx;
  - my;
  - mz.

Isto ajuda a perceber em que eixo aparece a perturbacao magnetica. O node ainda
nao publica uma mensagem propria; por agora serve como ferramenta de estudo e
debug atraves dos logs.
"""

from collections import deque
import math

from mag658_msgs.msg import MagData
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class MagAnalysis(Node):
    """Node experimental para analisar mx, my e mz de forma independente."""

    # ---------------------------------------------------------------------
    # Constructor
    # ---------------------------------------------------------------------
    def __init__(self):
        super().__init__('mag_analysis')

        self.sub = self.create_subscription(
            MagData,
            '/mag658/data',
            self.callback,
            qos_profile_sensor_data
        )

        self.max_samples = 1500
        self.min_samples = 500

        self.t_buf = deque(maxlen=self.max_samples)
        self.mx_buf = deque(maxlen=self.max_samples)
        self.my_buf = deque(maxlen=self.max_samples)
        self.mz_buf = deque(maxlen=self.max_samples)

        self.short_window = 150
        self.last_t = None
        self.last_log_time = None

    # ---------------------------------------------------------------------
    # Callback principal
    # ---------------------------------------------------------------------
    def callback(self, msg: MagData):
        """Calcula score independente para mx, my e mz."""
        mx = float(msg.mag_x_microtesla)
        my = float(msg.mag_y_microtesla)
        mz = float(msg.mag_z_microtesla)

        packet_number = int(msg.packet_number)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Se o magnetometro vier invalido, nao ha analise possivel.
        if any(math.isnan(v) for v in [mx, my, mz]):
            return

        self.mx_buf.append(mx)
        self.my_buf.append(my)
        self.mz_buf.append(mz)
        self.t_buf.append(t)

        if self.last_t is None:
            self.last_t = t
            return

        dt = t - self.last_t
        self.last_t = t
        fs = 1.0 / dt if dt > 0 else math.nan

        if len(self.mx_buf) < self.min_samples:
            return

        mx_arr = np.array(self.mx_buf, dtype=float)
        my_arr = np.array(self.my_buf, dtype=float)
        mz_arr = np.array(self.mz_buf, dtype=float)

        x_background = float(np.median(mx_arr))
        y_background = float(np.median(my_arr))
        z_background = float(np.median(mz_arr))

        current_mx = float(np.median(mx_arr[-self.short_window:]))
        current_my = float(np.median(my_arr[-self.short_window:]))
        current_mz = float(np.median(mz_arr[-self.short_window:]))

        res_x = current_mx - x_background
        res_y = current_my - y_background
        res_z = current_mz - z_background

        score_x = self.axis_score(mx_arr, x_background, res_x)
        score_y = self.axis_score(my_arr, y_background, res_y)
        score_z = self.axis_score(mz_arr, z_background, res_z)

        # Log limitado a 1 vez por segundo para observar a experiencia.
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_log_time is None or now - self.last_log_time > 1.0:
            self.last_log_time = now
            self.get_logger().info(
                f'mx={current_mx:.3f} res_x={res_x:.3f} score_x={score_x:.2f} '
                f'my={current_my:.3f} res_y={res_y:.3f} score_y={score_y:.2f} '
                f'mz={current_mz:.3f} res_z={res_z:.3f} score_z={score_z:.2f} '
                f'dt={dt:.3f}s fs={fs:.2f}Hz packet={packet_number}'
            )

    # ---------------------------------------------------------------------
    # Calculo auxiliar
    # ---------------------------------------------------------------------
    @staticmethod
    def axis_score(values, background, residual):
        """Calcula score robusto de um eixo usando MAD."""
        mad = float(np.median(np.abs(values - background)))
        sigma = 1.4826 * mad

        if sigma < 1e-6:
            return 0.0

        return abs(residual) / sigma


def main():
    """Entry point manual para a variante experimental."""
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
