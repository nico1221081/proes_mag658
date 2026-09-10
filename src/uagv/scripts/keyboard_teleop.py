#!/usr/bin/env python3
"""
Teleoperacao do UAGV pelo teclado.

Publica Twist em /cmd_vel a ritmo fixo. As teclas nao mandam o robo andar uma
distancia: alteram a velocidade pedida, que fica a ser publicada ate se
mudar outra vez ou parar.

Publicar sempre, mesmo parado, e de proposito: o motor_driver corta os
motores se ficar sem comandos, por isso o silencio conta como paragem.
"""
import os
import select
import sys
import termios
import tty

def configure_ros_discovery():
    """Prepara a descoberta do ROS 2 antes de importar o rclpy.

    O robo e o portatil estao em maquinas diferentes e, por omissao, o ROS 2
    so procura nodes na propria maquina. Estas variaveis alargam a procura a
    sub-rede e apontam para o perfil do Fast DDS instalado com o pacote.

    Tem de correr antes do `import rclpy`, porque o middleware le estas
    variaveis uma unica vez, quando e carregado. E por isso que os imports do
    ROS estao mais abaixo, e nao no topo do ficheiro como e habitual.
    """
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = os.environ.get("UAGV_DISCOVERY_RANGE", "SUBNET")
    os.environ.setdefault("ROS_STATIC_PEERS", "")
    os.environ.setdefault("ROS_SUPER_CLIENT", "TRUE")

    if "FASTRTPS_DEFAULT_PROFILES_FILE" in os.environ:
        return

    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if not prefix:
            continue
        candidate = os.path.join(prefix, "share", "uagv", "config", "fastdds_pc.xml")
        if os.path.exists(candidate):
            os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = candidate
            os.environ["FASTDDS_DEFAULT_PROFILES_FILE"] = candidate
            return


configure_ros_discovery()

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


HELP = """
Keyboard teleop for UAGV

  w/x : increase/decrease linear speed
  a/d : increase/decrease angular speed
  s   : stop
  space: stop
  q   : quit

Keep this terminal focused while driving.
"""


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__("keyboard_teleop")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("linear_step", 0.01)
        self.declare_parameter("angular_step", 0.10)
        self.declare_parameter("max_linear_m_s", 0.10)
        self.declare_parameter("max_angular_rad_s", 1.0)
        self.declare_parameter("publish_hz", 10.0)

        self.cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        self.linear_step = float(self.get_parameter("linear_step").value)
        self.angular_step = float(self.get_parameter("angular_step").value)
        self.max_linear = float(self.get_parameter("max_linear_m_s").value)
        self.max_angular = float(self.get_parameter("max_angular_rad_s").value)
        publish_hz = float(self.get_parameter("publish_hz").value)

        # Velocidades atuais. As teclas mexem nestes valores; o timer trata
        # de as publicar.
        self.linear = 0.0
        self.angular = 0.0

        self.publisher = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.timer = self.create_timer(1.0 / publish_hz, self.publish_command)

        self.get_logger().info(f"Publishing Twist commands to {self.cmd_vel_topic}")

    def handle_key(self, key):
        """Cada tecla soma ou subtrai um passo, dentro dos limites."""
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

        if key in ("w", "x", "a", "d", "s", " "):
            print(f"linear={self.linear:+.2f} m/s angular={self.angular:+.2f} rad/s")

    def publish_command(self):
        msg = Twist()
        msg.linear.x = self.linear
        msg.angular.z = self.angular
        self.publisher.publish(msg)

    def stop(self):
        """Zera as velocidades e publica logo, ao sair."""
        self.linear = 0.0
        self.angular = 0.0
        self.publish_command()

    @staticmethod
    def clamp(value, min_value, max_value):
        return max(min_value, min(max_value, value))


def get_key(timeout=0.05):
    """Le uma tecla se houver alguma, sem bloquear."""
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if ready:
        return sys.stdin.read(1)
    return None


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()
    old_settings = termios.tcgetattr(sys.stdin)
    print(HELP)

    try:
        # Modo cbreak: le teclas uma a uma, sem esperar por Enter. O terminal
        # e reposto no finally, mesmo que algo rebente pelo meio.
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            key = get_key()
            if key is None:
                continue
            if key == "q" or key == "\x03":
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
