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

        self.sub = self.create_subscription(
            MagData,
            "/mag658/data",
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

    def callback(self, msg: MagData):
        mx = float(msg.mag_x_microtesla)
        my = float(msg.mag_y_microtesla)
        mz = float(msg.mag_z_microtesla)

        packet_number = int(msg.packet_number)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Se o magnetómetro vier inválido, não há análise possível.
        if any(math.isnan(v) for v in [mx, my, mz]):
            return
        
        self.mx_buf.append(mx)
        self.my_buf.append(my)
        self.mz_buf.append(mz)

        self.t_buf.append(t)

        if self.last_t is None:
            self.last_t = t
            return
        
        dt = t -self.last_t
        self.last_t = t

        fs = 1.0 / dt if dt > 0 else math.nan

        if len(self.mx_buf) < self.min_samples:
            return
        
        mx_arr = np.array(self.mx_buf, dtype=float)
        my_arr = np.array(self.my_buf, dtype=float)
        mz_arr = np.array(self.mz_buf, dtype=float)
        t_arr = np.array(self.t_buf, dtype=float)

        x_background = float(np.median(mx_arr))
        y_background = float(np.median(my_arr))
        z_background = float(np.median(mz_arr))

        current_mx = float(np.median(mx_arr[-self.short_window:]))
        current_my = float(np.median(my_arr[-self.short_window:]))
        current_mz = float(np.median(mz_arr[-self.short_window:]))

        res_x = current_mx - x_background
        res_y = current_my - y_background
        res_z = current_mz - z_background

        mad_x = float(np.median(np.abs(mx_arr - x_background)))
        mad_y = float(np.median(np.abs(my_arr - y_background)))
        mad_z = float(np.median(np.abs(mz_arr - z_background)))

        sigma_x = 1.4826 * mad_x
        sigma_y = 1.4826 * mad_y
        sigma_z = 1.4826 * mad_z

        if sigma_x < 1e-6:
            score_x = 0.0
        else:
            score_x = abs(res_x) / sigma_x

        if sigma_y < 1e-6:
            score_y = 0.0
        else:
            score_y = abs(res_y) / sigma_y

        if sigma_z < 1e-6:
            score_z = 0.0
        else:
            score_z = abs(res_z) / sigma_z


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
        