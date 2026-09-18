"""
Visualizacao em tempo real do MAG658: modulo do campo, os tres eixos, e o
modulo da aceleracao — com a banda de decisao do mag_analysis sobreposta.

E uma ferramenta de apoio a demonstracao ao vivo e a depuracao da cadeia
magnetica. Nao faz parte da cadeia de processamento: so le dos topicos e
desenha, nao publica nada.

Subscreve:
  /mag658/data      (MagData)      -> Bx, By, Bz; |a| calculado aqui
  /mag658/analysis  (AnalyzedData) -> |B|, fundo, sigma, score, detected

Sobre o threshold: o mag_analysis nao publica o seu threshold, porque e um
parametro interno, nao um campo de AnalyzedData. Este node declara o seu
proprio parametro 'threshold', com a mesma omissao (5.0). Se o mag_analysis
estiver a correr com outro valor, arranca-se este node com o mesmo valor
para a banda desenhada corresponder a deteccao real:

  ros2 run mag_analysis_py mag_live_plot --ros-args -p threshold:=8.0

Executar (com o driver e o mag_analysis já a correr):
  ros2 run mag_analysis_py mag_live_plot
"""

import math
import threading
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import animation

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from mag658_msgs.msg import AnalyzedData, MagData

# Cores usadas tambem nos slides da defesa, para as duas coisas condizerem.
TEAL = '#0E6B63'
GOLD = '#B5761F'
RED = '#9A1A24'
INK = '#2A2622'


class MagLivePlot(Node):
    def __init__(self):
        super().__init__('mag_live_plot')

        self.declare_parameter('threshold', 5.0)
        self.declare_parameter('window_s', 30.0)
        self.threshold = float(self.get_parameter('threshold').value)
        self.window_s = float(self.get_parameter('window_s').value)

        # Um lock chega: quem escreve e a thread do rclpy.spin, quem le e a
        # thread principal (matplotlib). Sao as duas unicas a tocar nos
        # buffers.
        self.lock = threading.Lock()
        self.t0 = None

        # Buffers alimentados por /mag658/data.
        self.t_data = deque()
        self.mx = deque()
        self.my = deque()
        self.mz = deque()
        self.a_norm = deque()

        # Buffers alimentados por /mag658/analysis.
        self.t_an = deque()
        self.b_norm = deque()
        self.background = deque()
        self.sigma = deque()
        self.detected_t = deque()
        self.detected_b = deque()

        self.create_subscription(
            MagData, '/mag658/data', self._on_data, qos_profile_sensor_data)
        self.create_subscription(
            AnalyzedData, '/mag658/analysis', self._on_analysis,
            qos_profile_sensor_data)

        self.get_logger().info(
            f'mag_live_plot pronto — threshold={self.threshold:.1f}, '
            f'janela={self.window_s:.0f}s. Confirma que o threshold '
            'corresponde ao do mag_analysis em execucao.'
        )

    def _stamp_to_sec(self, header) -> float:
        t = header.stamp.sec + header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = t
        return t - self.t0

    def _trim(self, tbuf: deque, *bufs: deque) -> None:
        """Descarta o que ja saiu da janela de tempo mostrada."""
        if not tbuf:
            return
        limit = tbuf[-1] - self.window_s
        while tbuf and tbuf[0] < limit:
            tbuf.popleft()
            for b in bufs:
                if b:
                    b.popleft()

    def _on_data(self, msg: MagData) -> None:
        mx, my, mz = msg.mag_x_microtesla, msg.mag_y_microtesla, msg.mag_z_microtesla
        if any(math.isnan(v) for v in (mx, my, mz)):
            return

        ax, ay, az = msg.accel_x_g, msg.accel_y_g, msg.accel_z_g
        a_norm = math.nan if any(math.isnan(v) for v in (ax, ay, az)) \
            else math.sqrt(ax * ax + ay * ay + az * az)

        t = self._stamp_to_sec(msg.header)
        with self.lock:
            self.t_data.append(t)
            self.mx.append(mx)
            self.my.append(my)
            self.mz.append(mz)
            self.a_norm.append(a_norm)
            self._trim(self.t_data, self.mx, self.my, self.mz, self.a_norm)

    def _on_analysis(self, msg: AnalyzedData) -> None:
        t = self._stamp_to_sec(msg.header)
        with self.lock:
            self.t_an.append(t)
            self.b_norm.append(msg.b_norm)
            self.background.append(msg.background)
            self.sigma.append(msg.sigma)
            self._trim(self.t_an, self.b_norm, self.background, self.sigma)

            # Pontos marcados como deteccao pelo mag_analysis (score real,
            # nao o threshold local), so para o marcador visual.
            if msg.detected:
                self.detected_t.append(t)
                self.detected_b.append(msg.b_norm)
                limit = t - self.window_s
                while self.detected_t and self.detected_t[0] < limit:
                    self.detected_t.popleft()
                    self.detected_b.popleft()


def _build_figure(node: MagLivePlot):
    fig, (ax_b, ax_axes, ax_acc) = plt.subplots(
        3, 1, figsize=(10, 8), sharex=True)
    fig.canvas.manager.set_window_title('MAG658 — ao vivo')

    line_b, = ax_b.plot([], [], color=TEAL, lw=1.3, label='|B| medido')
    line_bg, = ax_b.plot([], [], color=RED, lw=1.1, ls='--', label='fundo (mediana)')
    scat_det = ax_b.scatter([], [], color=RED, s=22, zorder=5, label='detected')
    band_holder = {'poly': None}
    ax_b.set_ylabel('|B|  [µT]')
    ax_b.set_title('Módulo do campo magnético e banda de deteção')
    ax_b.legend(loc='upper left', fontsize=8, frameon=False)

    line_x, = ax_axes.plot([], [], color=TEAL, lw=1.0, label='Bx')
    line_y, = ax_axes.plot([], [], color=GOLD, lw=1.0, label='By')
    line_z, = ax_axes.plot([], [], color=RED, lw=1.0, label='Bz')
    ax_axes.set_ylabel('Componente  [µT]')
    ax_axes.set_title('Três eixos do magnetómetro')
    ax_axes.legend(loc='upper left', ncol=3, fontsize=8, frameon=False)

    line_a, = ax_acc.plot([], [], color=INK, lw=1.1, label='|a|')
    ax_acc.set_ylabel('|a|  [g]')
    ax_acc.set_xlabel('Tempo  [s]')
    ax_acc.set_title('Módulo da aceleração')
    ax_acc.legend(loc='upper left', fontsize=8, frameon=False)

    for ax in (ax_b, ax_axes, ax_acc):
        ax.grid(True, color='#DDDDDD', linewidth=0.6)
    fig.tight_layout()

    def update(_frame):
        with node.lock:
            t_an = list(node.t_an)
            b_norm = list(node.b_norm)
            background = list(node.background)
            sigma = list(node.sigma)
            det_t = list(node.detected_t)
            det_b = list(node.detected_b)
            t_data = list(node.t_data)
            mx, my, mz = list(node.mx), list(node.my), list(node.mz)
            a_norm = list(node.a_norm)

        if t_an:
            line_b.set_data(t_an, b_norm)
            line_bg.set_data(t_an, background)
            # set_offsets exige sempre um array 2D (N,2) — uma lista vazia
            # vira um array 1D e faz rebentar o indexing lá dentro.
            scat_det.set_offsets(
                np.column_stack([det_t, det_b]) if det_t else np.empty((0, 2))
            )

            if band_holder['poly'] is not None:
                band_holder['poly'].remove()
            hi = [bg + node.threshold * s for bg, s in zip(background, sigma)]
            lo = [bg - node.threshold * s for bg, s in zip(background, sigma)]
            band_holder['poly'] = ax_b.fill_between(
                t_an, lo, hi, color=GOLD, alpha=0.15,
                label=f'banda ±{node.threshold:.1f}σ')
            ax_b.relim()
            ax_b.autoscale_view()

        if t_data:
            line_x.set_data(t_data, mx)
            line_y.set_data(t_data, my)
            line_z.set_data(t_data, mz)
            line_a.set_data(t_data, a_norm)
            ax_axes.relim()
            ax_axes.autoscale_view()
            ax_acc.relim()
            ax_acc.autoscale_view()

        tmax = max(t_an[-1] if t_an else 0.0, t_data[-1] if t_data else 0.0)
        if tmax > 0:
            for ax in (ax_b, ax_axes, ax_acc):
                ax.set_xlim(max(0.0, tmax - node.window_s), tmax + 0.5)

        artists = [line_b, line_bg, scat_det, line_x, line_y, line_z, line_a]
        if band_holder['poly'] is not None:
            artists.append(band_holder['poly'])
        return artists

    # cache_frame_data=False evita o aviso do matplotlib sobre memoria, já
    # que os dados vêm de fora (dos buffers do node), não são gerados aqui.
    ani = animation.FuncAnimation(
        fig, update, interval=200, blit=False, cache_frame_data=False)
    return fig, ani


def main():
    rclpy.init()
    node = MagLivePlot()

    # O ROS corre numa thread à parte; a principal fica livre para o
    # matplotlib, que em muitos backends só funciona na thread principal.
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    fig, ani = _build_figure(node)
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()
        node.destroy_node()


if __name__ == '__main__':
    main()
