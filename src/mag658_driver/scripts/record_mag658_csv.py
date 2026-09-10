#!/usr/bin/env python3
"""
Grava /mag658/data num ficheiro CSV.

Existe porque nem toda a analise se faz bem dentro do ROS. Com o CSV a maior
parte do trabalho pode ser feita depois em Python ou numa folha de calculo,
sem ter o sensor ligado nem o workspace montado.

Alem do carimbo temporal do sensor guarda-se tambem o instante em que a
mensagem chegou a este node, o que permite separar atrasos do sensor de
atrasos da cadeia ROS.
"""
import argparse
import csv
import os
import signal
import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from mag658_msgs.msg import MagData


# Uma coluna por campo do MagData, mais os dois tempos. A ordem desta lista e
# a ordem das colunas do ficheiro.
CSV_FIELDS = [
    "received_time_sec",
    "stamp_sec",
    "stamp_nanosec",
    "frame_id",
    "packet_number",
    "mag_x_microtesla",
    "mag_y_microtesla",
    "mag_z_microtesla",
    "accel_x_g",
    "accel_y_g",
    "accel_z_g",
    "temperature_celsius",
]


class Mag658CsvRecorder(Node):
    def __init__(self, topic, output_path):
        super().__init__("mag658_csv_recorder")
        self.output_path = output_path
        os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)

        # newline="" e o que o modulo csv pede, para nao duplicar mudancas
        # de linha no Windows.
        self.file = open(output_path, "w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.file, fieldnames=CSV_FIELDS)
        self.writer.writeheader()
        self.file.flush()

        self.count = 0
        self.subscription = self.create_subscription(
            MagData,
            topic,
            self.callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(f"Recording {topic} to {output_path}")

    def callback(self, msg):
        """Escreve uma linha por mensagem recebida."""
        now = self.get_clock().now().nanoseconds * 1e-9
        self.writer.writerow(
            {
                "received_time_sec": f"{now:.9f}",
                "stamp_sec": msg.header.stamp.sec,
                "stamp_nanosec": msg.header.stamp.nanosec,
                "frame_id": msg.header.frame_id,
                "packet_number": msg.packet_number,
                "mag_x_microtesla": msg.mag_x_microtesla,
                "mag_y_microtesla": msg.mag_y_microtesla,
                "mag_z_microtesla": msg.mag_z_microtesla,
                "accel_x_g": msg.accel_x_g,
                "accel_y_g": msg.accel_y_g,
                "accel_z_g": msg.accel_z_g,
                "temperature_celsius": msg.temperature_celsius,
            }
        )
        self.count += 1

        # Escrever no disco de 50 em 50 amostras. Se o node for morto a meio
        # do ensaio, perde-se pouca coisa, e mesmo assim nao se escreve a
        # cada mensagem.
        if self.count % 50 == 0:
            self.file.flush()
            self.get_logger().info(f"Recorded {self.count} samples")

    def close(self):
        """Fecha o ficheiro, garantindo que o ultimo bloco fica gravado."""
        if self.file.closed:
            return
        self.file.flush()
        self.file.close()
        self.get_logger().info(f"CSV closed after {self.count} samples")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Record /mag658/data to CSV.")
    parser.add_argument(
        "--topic",
        default="/mag658/data",
        help="MagData topic to subscribe to.",
    )
    parser.add_argument(
        "--output",
        default="data/mag658_data.csv",
        help="CSV output path.",
    )
    args = parser.parse_args(argv)

    # Apanhar os sinais a mao em vez de deixar o KeyboardInterrupt subir:
    # assim o ciclo sai em condicoes e o CSV e fechado antes de terminar.
    stop_event = threading.Event()

    def request_stop(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    rclpy.init()
    node = Mag658CsvRecorder(args.topic, args.output)

    try:
        while rclpy.ok() and not stop_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        stop_event.set()
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main(sys.argv[1:])
