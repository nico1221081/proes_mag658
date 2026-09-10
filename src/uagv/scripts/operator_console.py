#!/usr/bin/env python3
"""
Consola do operador, do lado do portatil.

E a outra ponta do robot_tcp_bridge. Liga-se ao robo por TCP, envia comandos
de velocidade a partir do teclado e mostra numa janela as imagens da camara
que vao chegando.

A ligacao reconecta sozinha: se a rede cair, a thread do socket fica a tentar
de segundo a segundo, sem ser preciso reiniciar a consola.
"""
import base64
import json
import select
import socket
import sys
import termios
import threading
import time
import tty

import cv2
import numpy as np
import rclpy
from rclpy.node import Node


HELP = """
UAGV operator console

  w/x : increase/decrease linear speed
  a/d : increase/decrease angular speed
  s   : stop
  space: stop
  q   : quit

Start the robot on the Pi first:
  ros2 launch uagv robot_bringup.launch.py
"""


class OperatorConsole(Node):
    def __init__(self):
        super().__init__("operator_console")
        self.declare_parameter("robot_host", "10.202.202.70")
        self.declare_parameter("robot_port", 8765)
        self.declare_parameter("window_name", "UAGV camera")
        self.declare_parameter("linear_step", 0.01)
        self.declare_parameter("angular_step", 0.10)
        self.declare_parameter("max_linear_m_s", 0.10)
        self.declare_parameter("max_angular_rad_s", 1.0)
        self.declare_parameter("publish_hz", 10.0)
        self.declare_parameter("warn_after_s", 5.0)

        self.robot_host = self.get_parameter("robot_host").value
        self.robot_port = int(self.get_parameter("robot_port").value)
        self.window_name = self.get_parameter("window_name").value
        self.linear_step = float(self.get_parameter("linear_step").value)
        self.angular_step = float(self.get_parameter("angular_step").value)
        self.max_linear = float(self.get_parameter("max_linear_m_s").value)
        self.max_angular = float(self.get_parameter("max_angular_rad_s").value)
        self.warn_after_s = float(self.get_parameter("warn_after_s").value)
        publish_hz = float(self.get_parameter("publish_hz").value)

        # Velocidades pedidas, alteradas pelo teclado e enviadas em ciclo.
        self.linear = 0.0
        self.angular = 0.0
        self.running = True

        self.sock = None
        self.sock_lock = threading.RLock()

        # A imagem chega pela thread do socket e e desenhada pelo timer, por
        # isso passa por aqui com um lock pelo meio.
        self.frame_lock = threading.Lock()
        self.latest_frame = None

        # Instantes usados para avisar o operador quando alguma coisa nunca
        # chegou a funcionar. Os flags evitam repetir o mesmo aviso.
        self.started_at = time.monotonic()
        self.last_connection_time = None
        self.last_image_time = None
        self.last_motor_telemetry_time = None
        self.warned_connection = False
        self.warned_image = False
        self.warned_motor_telemetry = False

        # Os comandos saem a ritmo fixo mesmo sem se carregar em teclas: e
        # isso que impede o robo de entrar em timeout enquanto anda.
        self.publish_timer = self.create_timer(1.0 / publish_hz, self.publish_command)
        self.display_timer = self.create_timer(1.0 / 30.0, self.display_latest_frame)
        self.warn_timer = self.create_timer(1.0, self.warn_if_quiet)

        self.receiver_thread = threading.Thread(target=self.connection_loop, daemon=True)
        self.receiver_thread.start()

        self.get_logger().info(
            f"Connecting to robot TCP bridge at {self.robot_host}:{self.robot_port}"
        )

    def connection_loop(self):
        """Mantem a ligacao ao robo, reconectando sempre que cair."""
        while self.running:
            try:
                sock = socket.create_connection((self.robot_host, self.robot_port), timeout=3.0)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                time.sleep(1.0)
                continue

            with self.sock_lock:
                self.close_socket_locked()
                self.sock = sock
            self.last_connection_time = time.monotonic()
            self.warned_connection = False
            self.get_logger().info("Connected to robot TCP bridge")

            try:
                with sock.makefile("r", encoding="utf-8") as stream:
                    for line in stream:
                        self.handle_bridge_message(line)
            except OSError:
                pass
            finally:
                with self.sock_lock:
                    if self.sock is sock:
                        self.close_socket_locked()
                if self.running:
                    self.get_logger().warning("Robot TCP bridge disconnected; reconnecting")
                    time.sleep(1.0)

    def handle_bridge_message(self, line):
        try:
            payload = json.loads(line)
        except json.JSONDecodeError:
            return

        msg_type = payload.get("type")
        if msg_type == "image":
            self.last_image_time = time.monotonic()
            self.handle_image(payload)
        elif msg_type == "motor_telemetry":
            self.last_motor_telemetry_time = time.monotonic()

    def handle_image(self, payload):
        """Descodifica o JPEG em base64 que veio do robo."""
        if payload.get("format") != "jpeg":
            return
        try:
            encoded = base64.b64decode(payload["data"])
            array = np.frombuffer(encoded, dtype=np.uint8)
            frame = cv2.imdecode(array, cv2.IMREAD_COLOR)
        except Exception as exc:
            self.get_logger().warning(f"Could not decode image from robot: {exc}")
            return

        if frame is None:
            return
        with self.frame_lock:
            self.latest_frame = frame

    def display_latest_frame(self):
        """Desenha a ultima imagem recebida.

        O OpenCV so pode ser chamado a partir da thread principal, por isso a
        thread do socket guarda a imagem e quem a desenha e este timer.
        """
        with self.frame_lock:
            # Copia dentro do lock: a thread do socket pode substituir o
            # frame enquanto o imshow ainda esta a le-lo.
            frame = None if self.latest_frame is None else self.latest_frame.copy()
        if frame is None:
            return
        cv2.imshow(self.window_name, frame)
        cv2.waitKey(1)

    def handle_key(self, key):
        """Traduz uma tecla numa alteracao de velocidade."""
        if key == "w":
            self.linear = self.clamp(self.linear + self.linear_step, -self.max_linear, self.max_linear)
        elif key == "x":
            self.linear = self.clamp(self.linear - self.linear_step, -self.max_linear, self.max_linear)
        elif key == "a":
            self.angular = self.clamp(self.angular + self.angular_step, -self.max_angular, self.max_angular)
        elif key == "d":
            self.angular = self.clamp(self.angular - self.angular_step, -self.max_angular, self.max_angular)
        elif key in ("s", " "):
            self.linear = 0.0
            self.angular = 0.0
        else:
            return

        print(f"linear={self.linear:+.2f} m/s angular={self.angular:+.2f} rad/s")

        # Enviar ja, sem esperar pelo timer: com o robo a andar, meio segundo
        # de atraso numa travagem faz diferenca.
        self.publish_command()

    def publish_command(self):
        self.send_json({
            "type": "cmd_vel",
            "linear": self.linear,
            "angular": self.angular,
        })

    def stop(self):
        """Para o robo a sair da consola.

        Envia-se tres vezes de proposito: se um dos pacotes se perder na rede
        sem fios, o robo ficava a andar com o ultimo comando valido ate ao
        timeout do controlador.
        """
        self.linear = 0.0
        self.angular = 0.0
        for _ in range(3):
            self.publish_command()
            time.sleep(0.03)

    def send_json(self, payload):
        data = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        with self.sock_lock:
            if self.sock is None:
                return
            try:
                self.sock.sendall(data)
            except OSError:
                self.close_socket_locked()

    def close_socket_locked(self):
        if self.sock is None:
            return
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass
        self.sock = None

    def warn_if_quiet(self):
        """Avisa o operador se alguma parte da cadeia nunca deu sinal.

        Sem isto, uma consola sem imagem parece estar apenas a arrancar
        devagar, quando na verdade pode faltar o bringup do lado do robo.
        """
        elapsed = time.monotonic() - self.started_at
        if elapsed < self.warn_after_s:
            return

        if self.last_connection_time is None and not self.warned_connection:
            self.get_logger().warning(
                f"No TCP connection to robot at {self.robot_host}:{self.robot_port}. "
                "Check robot_bringup on the Pi and Wi-Fi reachability."
            )
            self.warned_connection = True

        if self.last_connection_time is not None and self.last_image_time is None and not self.warned_image:
            self.get_logger().warning("Connected to robot, but no camera images received yet.")
            self.warned_image = True

        if (
            self.last_connection_time is not None
            and self.last_motor_telemetry_time is None
            and not self.warned_motor_telemetry
        ):
            self.get_logger().warning("Connected to robot, but no motor telemetry received yet.")
            self.warned_motor_telemetry = True

    def destroy_node(self):
        self.running = False
        with self.sock_lock:
            self.close_socket_locked()
        cv2.destroyAllWindows()
        super().destroy_node()

    @staticmethod
    def clamp(value, min_value, max_value):
        return max(min_value, min(max_value, value))


def get_key(timeout=0.03):
    """Le uma tecla se houver alguma, sem bloquear o ciclo principal."""
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if ready:
        return sys.stdin.read(1)
    return None


def main(args=None):
    rclpy.init(args=args)
    node = OperatorConsole()
    old_settings = termios.tcgetattr(sys.stdin)
    print(HELP)

    try:
        # Modo cbreak para ler teclas sem esperar por Enter. As definicoes
        # originais sao repostas no finally, mesmo se houver excecao.
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            key = get_key()
            if key is None:
                continue
            if key in ("q", "\x03"):
                break
            node.handle_key(key)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
