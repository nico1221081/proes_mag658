import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from mag658_msgs.msg import MagData
import math
from collections import deque

import numpy as np


class MagAnalysis(Node):
    def __init__(self):
        super().__init__("mag_analysis")
        self.get_logger().info("mag_analysis started")

        self.sub = self.create_subscription(
            MagData,
            "/mag658/data",
            self.callback,
            qos_profile_sensor_data
        )

        self.max_samples = 500
        self.min_samples = 50
        self.threshold = 5.0

        self.t_buf = deque(maxlen=self.max_samples)
        self.b_norm_buf = deque(maxlen=self.max_samples)
        self.a_norm_buf = deque(maxlen=self.max_samples)

        self.last_t = None
        self.last_log_time = None

        self.short_window = 5

        self.event_active = False
        self.event_id = 0

        self.event_start_t = None
        self.event_end_t = None

        self.event_peak_score = 0.0
        self.event_peak_abs_residual = 0.0
        self.event_peak_residual = 0.0

        self.event_sample_count = 0

    

    def callback(self, msg: MagData):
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

        # Guarda a amostra nos buffers.
        self.t_buf.append(t)
        self.b_norm_buf.append(b_norm)
        self.a_norm_buf.append(a_norm)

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

        # Estimativa robusta do ruído usando MAD.
        mad = float(np.median(np.abs(b_arr - background)))
        sigma = 1.4826 * mad

        # Score normalizado.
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
                f"|B|={b_norm:.3f} uT "
                f"|a|={a_norm:.3f} g "
                f"current={current:.3f} uT "
                f"bg={background:.3f} uT "
                f"res={residual:.3f} uT "
                f"sigma={sigma:.4f} "
                f"score={score:.2f} "
                f"detected={detected} "
                f"dt={dt:.3f}s "
                f"fs={fs:.2f}Hz "
                f"packet={packet_number} "
                f"temp={temperature:.2f}"
            )

        self.update_event_state(detected, t, score, residual)


    def update_event_state(self, detected, t, score, residual):
        if detected and not self.event_active:
            self.event_active = True
            self.event_id += 1
            self.event_start_t = t
            self.event_peak_score = score
            self.event_peak_abs_residual = abs(residual)
            self.event_peak_residual = residual
            self.event_sample_count = 1
            
            self.get_logger().warn(
                f"Magnetic anomaly START: event_id={self.event_id}, score={score:.2f}, residual={residual:.3f} uT"
            )
        elif detected and self.event_active:
            self.event_sample_count += 1

            if score > self.event_peak_score:
                self.event_peak_score = score
                self.get_logger().info(
                    f"Magnetic anomaly peak score: {score:.2f}"
                )

            if abs(residual) > self.event_peak_abs_residual:
                self.event_peak_abs_residual = abs(residual)
                self.event_peak_residual = residual
                self.get_logger().info(
                    f"Magnetic anomaly peak residual: {residual:.3f} uT"
                )

        elif not detected and self.event_active:
            self.event_active = False
            self.event_end_t = t

            duration = self.event_end_t - self.event_start_t

            self.get_logger().warn(
                f"Magnetic anomaly END id={self.event_id} "
                f"duration={duration:.2f}s "
                f"samples={self.event_sample_count} "
                f"peak_score={self.event_peak_score:.2f} "
                f"peak_residual={self.event_peak_residual:.3f} uT"
            )
        

def main():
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


if __name__ == "__main__":
    main()