"""
Geracao de comandos de movimento a partir da estimativa de alvo magnetico.

O node subscreve /mag658/target e publica Twist em /cmd_vel. A ideia e
simples: enquanto houver alvo, roda o robo para alinhar com a direcao
estimada e, depois de alinhado, anda em frente devagar.

  |bearing| > align_tolerance  -> so roda
  |bearing| <= align_tolerance -> roda pouco e avanca

Sem alvo, publica zeros. Nao ha aproximacao por gradiente nem paragem a
uma distancia alvo: a estimativa de direcao que vem do mag_localization
nao chega para isso.

Tres travoes, por ordem de prioridade:
  1. o servico /uagv/stop_motion, que fica travado ate ser libertado;
  2. o target_timeout, para o caso de o mag_localization parar de
     publicar (o robo nao pode continuar a andar as cegas);
  3. o cmd_timeout_s do proprio motor_driver, que ja para os motores
     0.5 s depois do ultimo /cmd_vel. Este ultimo esta fora deste node e
     e a rede de seguranca final.

Nota: este node ainda nao foi validado no robo.
"""

import math

from geometry_msgs.msg import Twist
from mag658_msgs.msg import TargetData
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool


class MagNavigation(Node):
    """Node ROS 2 que converte TargetData em comandos de velocidade."""

    def __init__(self):
        super().__init__('mag_navigation')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('publish_hz', 10.0)
        self.declare_parameter('max_linear_m_s', 0.06)
        self.declare_parameter('max_angular_rad_s', 0.6)
        self.declare_parameter('angular_gain', 0.8)
        self.declare_parameter('align_tolerance_rad', 0.35)
        self.declare_parameter('min_confidence', 0.2)
        self.declare_parameter('target_timeout_s', 1.0)

        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        publish_hz = float(self.get_parameter('publish_hz').value)
        self.max_linear = float(self.get_parameter('max_linear_m_s').value)
        self.max_angular = float(self.get_parameter('max_angular_rad_s').value)
        self.angular_gain = float(self.get_parameter('angular_gain').value)
        self.align_tolerance = float(self.get_parameter('align_tolerance_rad').value)
        self.min_confidence = float(self.get_parameter('min_confidence').value)
        self.target_timeout = float(self.get_parameter('target_timeout_s').value)

        self.sub = self.create_subscription(
            TargetData,
            '/mag658/target',
            self.on_target,
            qos_profile_sensor_data
        )

        self.pub = self.create_publisher(Twist, cmd_vel_topic, 10)

        self.srv = self.create_service(
            SetBool,
            '/uagv/stop_motion',
            self.on_stop_motion
        )

        self.timer = self.create_timer(1.0 / publish_hz, self.publish_command)

        self.stopped = False

        # Ultima estimativa recebida e quando chegou. A idade e o que permite
        # parar o robo se o mag_localization deixar de publicar.
        self.last_target = None
        self.last_target_time = None

        # Estado anterior, so para nao repetir a mesma linha no log.
        self.last_state = None

        self.get_logger().info(
            f'mag_navigation pronto. Comandos em {cmd_vel_topic}, '
            f'no maximo {self.max_linear:.2f} m/s e {self.max_angular:.2f} rad/s.'
        )

    # -----------------------------------------------------------------
    # Servico
    # -----------------------------------------------------------------
    def on_stop_motion(self, request, response):
        """data=True trava o movimento, data=False liberta."""
        self.stopped = bool(request.data)

        if self.stopped:
            # Zerar ja, sem esperar pelo proximo ciclo do timer.
            self.publish_twist(0.0, 0.0)
            response.message = 'Movimento travado. Chamar com data=false para libertar.'
        else:
            response.message = 'Movimento libertado.'

        response.success = True
        self.get_logger().warn(response.message)
        return response

    # -----------------------------------------------------------------
    # Alvo
    # -----------------------------------------------------------------
    def on_target(self, msg: TargetData):
        """Guarda a ultima estimativa util."""
        self.last_target = msg
        self.last_target_time = self.now_seconds()

    def now_seconds(self):
        """Relogio do node em segundos."""
        return self.get_clock().now().nanoseconds * 1e-9

    # -----------------------------------------------------------------
    # Ciclo de controlo
    # -----------------------------------------------------------------
    def publish_command(self):
        """Decide e publica o comando desta iteracao."""
        linear, angular, state = self.decide()

        # So escreve no log quando o estado muda, senao enche o terminal a
        # 10 Hz. Por isso e que o motivo nao leva numeros la dentro.
        if state != self.last_state:
            self.get_logger().info(f'Estado: {state}')
            self.last_state = state

        self.publish_twist(linear, angular)

    def decide(self):
        """Devolve (linear, angular, motivo) para o ciclo atual."""
        if self.stopped:
            return 0.0, 0.0, 'travado pelo operador'

        if self.last_target is None:
            return 0.0, 0.0, 'a espera da primeira estimativa'

        age = self.now_seconds() - self.last_target_time

        if age > self.target_timeout:
            return 0.0, 0.0, 'sem estimativa recente'

        target = self.last_target

        if not target.detection_enabled:
            return 0.0, 0.0, 'detecao desativada'

        if not target.target_present:
            return 0.0, 0.0, 'sem alvo'

        bearing = float(target.bearing_rad)

        # Sem direcao nao ha para onde rodar; melhor ficar quieto do que
        # escolher um lado ao acaso.
        if math.isnan(bearing):
            return 0.0, 0.0, 'direcao indisponivel'

        if float(target.confidence) < self.min_confidence:
            return 0.0, 0.0, 'confianca insuficiente'

        # Controlo proporcional simples sobre o erro angular, saturado no
        # limite configurado.
        angular = clamp(
            self.angular_gain * bearing, -self.max_angular, self.max_angular)

        # Enquanto o erro for grande, roda parado. So depois de alinhado e
        # que avanca, para nao andar a percorrer distancia na direcao errada.
        if abs(bearing) > self.align_tolerance:
            return 0.0, angular, 'a alinhar com o alvo'

        return self.max_linear, angular, 'a aproximar do alvo'

    def publish_twist(self, linear, angular):
        """Publica um Twist plano, so com linear.x e angular.z."""
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.pub.publish(msg)

    def stop(self):
        """
        Usado na saida, para nao deixar o robo com o ultimo comando.

        Mesmo sem isto o motor_driver acabaria por parar sozinho pelo
        cmd_timeout_s, mas meio segundo a andar sem ninguem ao leme e tempo
        a mais.
        """
        self.publish_twist(0.0, 0.0)


def clamp(value, low, high):
    """Limita value ao intervalo [low, high]."""
    return max(low, min(high, value))


def main():
    """Entry point instalado pelo setup.py como mag_navigation_node."""
    rclpy.init()
    node = MagNavigation()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
