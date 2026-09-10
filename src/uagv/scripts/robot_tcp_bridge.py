#!/usr/bin/env python3
"""
Ponte TCP entre o robo e a consola do operador.

O Raspberry Pi e o portatil do operador nem sempre estao na mesma rede, e o
DDS do ROS 2 nao atravessa bem NAT nem redes separadas. Em vez de andar a
lutar com a configuracao do DDS, esta ponte abre uma ligacao TCP normal e
troca mensagens em JSON, uma por linha.

Do operador para o robo vem comandos de velocidade; do robo para o operador
vao imagens da camara e telemetria dos motores. So se aceita um cliente de
cada vez: se aparecer outro, o anterior e fechado.
"""
import base64
import json
import socket
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from uagv_msgs.msg import MotorTelemetry


class RobotTcpBridge(Node):
    def __init__(self):
        super().__init__("robot_tcp_bridge")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8765)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("motor_telemetry_topic", "/motor/telemetry")
        self.declare_parameter("image_hz", 8.0)
        self.declare_parameter("jpeg_quality", 70)

        self.host = self.get_parameter("host").value
        self.port = int(self.get_parameter("port").value)
        self.cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        self.image_topic = self.get_parameter("image_topic").value
        self.motor_telemetry_topic = self.get_parameter("motor_telemetry_topic").value
        self.image_period = 1.0 / float(self.get_parameter("image_hz").value)
        self.jpeg_quality = int(self.get_parameter("jpeg_quality").value)

        self.bridge = CvBridge()
        self.running = True

        # Socket do operador ligado, ou None. O lock protege-o porque e
        # tocado pela thread do servidor e pelos callbacks do ROS.
        self.client = None
        self.client_lock = threading.RLock()

        # A camara publica muito mais depressa do que o que interessa enviar
        # pela rede. Este instante marca quando pode sair a proxima imagem.
        self.next_image_time = 0.0

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )
        self.telemetry_sub = self.create_subscription(
            MotorTelemetry,
            self.motor_telemetry_topic,
            self.motor_telemetry_callback,
            qos_profile_sensor_data,
        )

        # O servidor corre a parte para nao bloquear o executor do ROS.
        self.server_thread = threading.Thread(target=self.server_loop, daemon=True)
        self.server_thread.start()
        self.get_logger().info(
            f"TCP bridge listening on {self.host}:{self.port}; "
            f"publishing commands to {self.cmd_vel_topic}"
        )

    def server_loop(self):
        """Aceita ligacoes do operador, uma de cada vez."""
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
            # SO_REUSEADDR evita ter de esperar pelo TIME_WAIT quando se
            # reinicia o node logo a seguir a fechar.
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((self.host, self.port))
            server.listen(1)

            # Timeout no accept para o ciclo poder reparar que self.running
            # passou a False e sair.
            server.settimeout(1.0)

            while self.running:
                try:
                    client, address = server.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break

                # TCP_NODELAY: os comandos sao pacotes pequenos e nao podem
                # ficar a espera que o Nagle junte varios.
                client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                with self.client_lock:
                    self.close_client_locked()
                    self.client = client

                self.get_logger().info(f"Operator connected from {address[0]}:{address[1]}")
                threading.Thread(
                    target=self.client_loop,
                    args=(client, address),
                    daemon=True,
                ).start()

    def client_loop(self, client, address):
        """Le mensagens do operador ate a ligacao cair."""
        try:
            with client.makefile("r", encoding="utf-8") as stream:
                for line in stream:
                    self.handle_message(line)
        except OSError:
            pass
        finally:
            with self.client_lock:
                # So limpar se ainda for este cliente: entretanto pode ter
                # entrado outro que tomou o lugar.
                if self.client is client:
                    self.close_client_locked()

            # Ligacao perdida com o robo em movimento e o pior caso possivel.
            self.publish_stop()
            self.get_logger().info(f"Operator disconnected from {address[0]}:{address[1]}")

    def handle_message(self, line):
        """Interpreta uma linha JSON vinda do operador."""
        try:
            payload = json.loads(line)
        except json.JSONDecodeError:
            # Linha truncada ou lixo na ligacao: ignora-se e continua.
            return

        if payload.get("type") != "cmd_vel":
            return

        msg = Twist()
        msg.linear.x = float(payload.get("linear", 0.0))
        msg.angular.z = float(payload.get("angular", 0.0))
        self.cmd_pub.publish(msg)

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def image_callback(self, msg):
        """Converte a imagem para JPEG e envia, a ritmo limitado."""
        # Descartar as imagens que chegam antes da hora. E melhor deitar fora
        # aqui do que encher o socket e ficar com atraso a acumular.
        now = time.monotonic()
        if now < self.next_image_time:
            return
        self.next_image_time = now + self.image_period

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warning(f"Could not convert camera image: {exc}")
            return

        # JPEG em vez da imagem crua: um frame BGR completo nao cabe numa
        # ligacao sem fios com folga suficiente.
        ok, encoded = cv2.imencode(
            ".jpg",
            frame,
            [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality],
        )
        if not ok:
            return

        self.send_json({
            "type": "image",
            "format": "jpeg",
            "stamp": time.time(),
            "data": base64.b64encode(encoded).decode("ascii"),
        })

    @staticmethod
    def stamp_to_seconds(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    @staticmethod
    def wheel_to_dict(wheel):
        return {
            "ticks": int(wheel.ticks),
            "delta_ticks": int(wheel.delta_ticks),
            "measured_angular_velocity_rad_s": wheel.measured_angular_velocity_rad_s,
            "measured_linear_velocity_m_s": wheel.measured_linear_velocity_m_s,
            "measured_angular_acceleration_rad_s2": wheel.measured_angular_acceleration_rad_s2,
            "measured_linear_acceleration_m_s2": wheel.measured_linear_acceleration_m_s2,
            "target_angular_velocity_rad_s": wheel.target_angular_velocity_rad_s,
            "target_linear_velocity_m_s": wheel.target_linear_velocity_m_s,
            "target_angular_acceleration_rad_s2": wheel.target_angular_acceleration_rad_s2,
            "target_linear_acceleration_m_s2": wheel.target_linear_acceleration_m_s2,
            "pwm_percent": wheel.pwm_percent,
            "pid_error_rad_s": wheel.pid_error_rad_s,
            "pwm_saturated": bool(wheel.pwm_saturated),
        }

    def motor_telemetry_callback(self, msg):
        left = msg.left_wheel
        right = msg.right_wheel
        self.send_json({
            "type": "motor_telemetry",
            "stamp": self.stamp_to_seconds(msg.header.stamp),
            "dt_s": msg.dt_s,
            "command_age_s": msg.command_age_s,
            "command_timed_out": bool(msg.command_timed_out),
            "pose": {
                "x_m": msg.x_m,
                "y_m": msg.y_m,
                "yaw_rad": msg.yaw_rad,
            },
            "measured": {
                "linear_velocity_m_s": msg.measured_linear_velocity_m_s,
                "angular_velocity_rad_s": msg.measured_angular_velocity_rad_s,
                "linear_acceleration_m_s2": msg.measured_linear_acceleration_m_s2,
                "angular_acceleration_rad_s2": msg.measured_angular_acceleration_rad_s2,
            },
            "target": {
                "linear_velocity_m_s": msg.target_linear_velocity_m_s,
                "angular_velocity_rad_s": msg.target_angular_velocity_rad_s,
                "linear_acceleration_m_s2": msg.target_linear_acceleration_m_s2,
                "angular_acceleration_rad_s2": msg.target_angular_acceleration_rad_s2,
            },
            "left_wheel": self.wheel_to_dict(left),
            "right_wheel": self.wheel_to_dict(right),
            "data": [
                left.measured_angular_velocity_rad_s,
                right.measured_angular_velocity_rad_s,
                left.target_angular_velocity_rad_s,
                right.target_angular_velocity_rad_s,
                left.pwm_percent,
                right.pwm_percent,
            ],
        })

    def send_json(self, payload):
        """Envia um objeto JSON terminado em newline.

        O separador e a newline, por isso do outro lado basta ler linha a
        linha. Os separadores compactos poupam bytes nas imagens em base64.
        """
        data = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        with self.client_lock:
            if self.client is None:
                return
            try:
                self.client.sendall(data)
            except OSError:
                self.close_client_locked()

    def close_client_locked(self):
        if self.client is None:
            return
        try:
            self.client.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.client.close()
        except OSError:
            pass
        self.client = None

    def destroy_node(self):
        # Parar o servidor antes de o node desaparecer, senao a thread fica a
        # tentar usar publishers ja destruidos.
        self.running = False
        with self.client_lock:
            self.close_client_locked()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotTcpBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Ultimo comando a sair e sempre velocidade nula.
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
