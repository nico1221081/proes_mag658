#!/usr/bin/env python3
"""
Mostra numa janela as imagens da camara do robo.

Serve para ver a camara quando se esta na mesma rede que o robo e o ROS 2
consegue falar diretamente. Quando isso nao acontece, usa-se antes o
operator_console, que passa pela ponte TCP.
"""
import os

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

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class CameraViewer(Node):
    def __init__(self):
        super().__init__("camera_viewer")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("window_name", "UAGV camera")
        self.declare_parameter("encoding", "bgr8")

        self.image_topic = self.get_parameter("image_topic").value
        self.window_name = self.get_parameter("window_name").value
        self.encoding = self.get_parameter("encoding").value
        self.bridge = CvBridge()

        self.subscription = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(f"Showing images from {self.image_topic}")

    def image_callback(self, msg):
        """Converte a mensagem do ROS para imagem OpenCV e mostra-a."""
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding=self.encoding)
        except Exception as exc:
            # Acontece quando a camara publica noutro formato que nao o
            # configurado. Avisa-se e continua-se, sem deitar o node abaixo.
            self.get_logger().warning(f"Could not convert image: {exc}")
            return

        cv2.imshow(self.window_name, frame)

        # O waitKey e o que faz o OpenCV desenhar a janela. Sem ele fica tudo
        # cinzento, mesmo com imagens a chegar.
        cv2.waitKey(1)

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
