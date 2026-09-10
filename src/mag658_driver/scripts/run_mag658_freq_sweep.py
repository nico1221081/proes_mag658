#!/usr/bin/env python3
"""
Varrimento de frequencias de aquisicao do MAG658.

O objetivo e responder a uma pergunta: ate que ponto o sensor entrega a taxa
de amostragem que lhe pedimos? Fazer isto a mao da muito trabalho, porque cada
ponto de ensaio obriga a mudar parametros, arrancar o node, ligar o streaming,
gravar uns minutos, parar tudo e apontar os contadores. Este script faz essa
sequencia sozinho para uma lista de valores de scan_time_delay.

Para cada ponto:
  1. arranca o mag658_coms_analysis com o scan_time_delay do ponto;
  2. espera que o servico /mag658/set_streaming apareca;
  3. arranca um `ros2 bag record` numa pasta so para este ponto;
  4. liga o streaming e deixa correr o tempo pedido;
  5. desliga o streaming, para o bag e guarda a ultima CommDiagnostics.

Depois compara os contadores com os criterios de aceitacao. Um ponto e
reprovado se houver qualquer erro de comunicacao, se o maior intervalo entre
amostras passar de max_gap_multiplier vezes o intervalo pedido, ou se a
frequencia media ficar abaixo de min_frequency_ratio da frequencia esperada.

Quando um ponto reprova, o script repete-o uma vez. Se voltar a reprovar,
assume que encontrou o limite e faz dois ensaios de confirmacao mais longos:
um no ultimo ponto que passou e outro no primeiro que reprovou.

Resultados: um rosbag por ponto, um .summary.json por ponto, e um summary.csv
e summary.json com a campanha toda.

Exemplo:
    ros2 run mag658_driver run_mag658_freq_sweep.py --dry-run
"""

import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path

import rclpy
from mag658_msgs.msg import CommDiagnostics
from rclpy.node import Node
from std_srvs.srv import SetBool


# Alem dos dados e dos diagnosticos, vale a pena gravar /rosout: se um ponto
# correr mal, os avisos do driver ficam no mesmo bag que os dados.
TOPICS_TO_RECORD = [
    "/mag658/data",
    "/mag658/comm_diagnostics",
    "/rosout",
    "/parameter_events",
]


@dataclass
class TestPoint:
    """Um ponto de ensaio: uma configuracao e o tempo que fica a correr."""

    name: str
    scan_time_delay_ms: int
    duration_s: int
    repeat_count: int
    expected_frequency_hz: float
    confirmation: bool = False
    repeat_attempt: bool = False


@dataclass
class TestResult:
    """Resultado de um ponto de ensaio.

    A ordem dos campos e a ordem das colunas do summary.csv, por isso convem
    nao andar a trocar campos de sitio sem necessidade.
    """

    name: str
    bag_dir: str
    scan_time_delay_ms: int
    expected_frequency_hz: float
    repeat_count: int
    duration_s: int
    result: str
    reasons: str
    mean_frequency_hz: float
    loss_percent: float
    lost_packets: int
    checksum_errors: int
    framing_errors: int
    duplicate_packets: int
    out_of_order_packets: int
    dropped_raw_packets: int
    max_gap_ms: float
    autoscan_packets: int
    published_packets: int
    bytes_received: int


class SweepMonitor(Node):
    """Node auxiliar: ouve os diagnosticos e chama o servico de streaming."""

    def __init__(self):
        super().__init__("mag658_frequency_sweep_runner")

        # Guarda-se sempre a ultima mensagem recebida. No fim de cada ponto e
        # essa que interessa, porque os contadores sao acumulados desde o
        # arranque do node.
        self.last_diagnostics = None

        self.create_subscription(
            CommDiagnostics,
            "/mag658/comm_diagnostics",
            self._diagnostics_callback,
            10,
        )
        self.streaming_client = self.create_client(SetBool, "/mag658/set_streaming")

    def _diagnostics_callback(self, msg):
        self.last_diagnostics = msg

    def wait_for_streaming_service(self, timeout_s):
        """Espera que o driver anuncie /mag658/set_streaming."""
        deadline = time.monotonic() + timeout_s

        while time.monotonic() < deadline:
            if self.streaming_client.wait_for_service(timeout_sec=0.5):
                return True
            rclpy.spin_once(self, timeout_sec=0.1)

        return False

    def set_streaming(self, enabled, timeout_s=10.0):
        """Liga ou desliga a aquisicao. Devolve (sucesso, mensagem)."""
        request = SetBool.Request()
        request.data = enabled

        future = self.streaming_client.call_async(request)
        deadline = time.monotonic() + timeout_s

        # Chamada assincrona com spin a mao, para nao bloquear o executor.
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if future.done():
                response = future.result()
                if response is None:
                    return False, "no response"
                return bool(response.success), str(response.message)

        return False, "service call timed out"

    def start_streaming_when_ready(self, timeout_s):
        """Insiste no set_streaming(True) ate o sensor aceitar.

        O servico existe assim que o node arranca, mas so aceita o pedido
        depois de o sensor responder ao REQ_SERIALNO e o endereco ser
        conhecido. Ate la a resposta vem com success=false, e a unica coisa a
        fazer e tentar outra vez daqui a um segundo.
        """
        deadline = time.monotonic() + timeout_s
        last_message = ""

        while rclpy.ok() and time.monotonic() < deadline:
            success, message = self.set_streaming(True, timeout_s=5.0)
            if success:
                return True, message
            last_message = message
            time.sleep(1.0)

        return False, last_message or "timed out waiting for sensor readiness"


# ---------------------------------------------------------------------------
# Argumentos
# ---------------------------------------------------------------------------
def parse_args():
    """Le a linha de comandos e valida o que nao pode passar."""
    parser = argparse.ArgumentParser(
        description="Run a MAG658 frequency sweep with rosbag recording.",
    )
    parser.add_argument(
        "--params-file",
        default="src/mag658_driver/config/mag658_driver.yaml",
        help="Parameter YAML passed to mag658_coms_analysis.",
    )
    parser.add_argument(
        "--output-root",
        default="bags",
        help="Root directory where campaign folders are created.",
    )
    parser.add_argument(
        "--campaign-name",
        default=None,
        help="Optional campaign directory name. Defaults to mag658_freq_sweep_TIMESTAMP.",
    )
    parser.add_argument(
        "--time-delays-ms",
        nargs="+",
        type=int,
        default=[1000, 500, 200, 100, 50, 20, 10],
        help="Sweep points in milliseconds.",
    )
    parser.add_argument(
        "--duration-s",
        type=int,
        default=120,
        help="Duration of each sweep point.",
    )
    parser.add_argument(
        "--confirmation-duration-s",
        type=int,
        default=300,
        help="Duration for last-stable and first-unstable confirmation tests.",
    )
    parser.add_argument(
        "--no-confirmation",
        action="store_true",
        help="Skip the 5 minute confirmation tests after a repeated failure.",
    )
    parser.add_argument(
        "--data-type",
        type=int,
        default=3,
        choices=[1, 2, 3],
        help="MAG658 data type: 1=mag, 2=accel, 3=both.",
    )
    parser.add_argument(
        "--average-count",
        type=int,
        default=1,
        help="MAG658 averaging count.",
    )
    parser.add_argument(
        "--start-delay-ms",
        type=int,
        default=100,
        help="Delay before the first measurement.",
    )
    parser.add_argument(
        "--baudrate",
        type=int,
        default=115200,
        help="Serial baudrate parameter passed to the driver.",
    )
    parser.add_argument(
        "--service-timeout-s",
        type=float,
        default=30.0,
        help="Time to wait for /mag658/set_streaming after launching the node.",
    )
    parser.add_argument(
        "--bag-startup-s",
        type=float,
        default=2.0,
        help="Delay after starting rosbag before enabling streaming.",
    )
    parser.add_argument(
        "--settle-after-stop-s",
        type=float,
        default=2.0,
        help="Delay after disabling streaming before stopping the bag.",
    )
    parser.add_argument(
        "--min-frequency-ratio",
        type=float,
        default=0.8,
        help="FAIL if mean frequency is below this fraction of expected.",
    )
    parser.add_argument(
        "--max-gap-multiplier",
        type=float,
        default=3.0,
        help="FAIL if max_gap_ms is above this multiple of scan_time_delay.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print the tests that would run without starting ROS processes.",
    )
    args = parser.parse_args()
    validate_args(parser, args)
    return args


def validate_args(parser, args):
    """Rejeita configuracoes que o sensor nao aceita."""
    if args.duration_s <= 0:
        parser.error("--duration-s must be positive")
    if args.confirmation_duration_s <= 0:
        parser.error("--confirmation-duration-s must be positive")

    # Limites que vem do protocolo do sensor: a media interna vai de 1 a 256 e
    # os atrasos tem um minimo de 10 ms.
    if args.average_count < 1 or args.average_count > 256:
        parser.error("--average-count must be between 1 and 256")
    if args.start_delay_ms < 10:
        parser.error("--start-delay-ms must be at least 10 ms")
    if any(delay_ms < 10 for delay_ms in args.time_delays_ms):
        parser.error("--time-delays-ms values must be at least 10 ms")

    # O sensor suporta outras taxas, mas mudar de baudrate obriga a negociar
    # com o BRD_SET_BAUD e o driver ainda nao faz isso de forma segura.
    if args.baudrate != 115200:
        parser.error(
            "--baudrate must remain 115200 for this script; the driver does "
            "not implement safe BRD_SET_BAUD negotiation yet"
        )


# ---------------------------------------------------------------------------
# Construcao dos pontos de ensaio
# ---------------------------------------------------------------------------
def make_campaign_dir(output_root, campaign_name):
    """Cria a pasta da campanha. Falha de proposito se ja existir."""
    if campaign_name is None:
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        campaign_name = f"mag658_freq_sweep_{timestamp}"

    campaign_dir = output_root / campaign_name
    campaign_dir.mkdir(parents=True, exist_ok=False)
    return campaign_dir


def repeat_count_for(duration_s, delay_ms):
    """Quantas aquisicoes pedir ao sensor para cobrir a duracao do ensaio.

    Arredonda-se para cima: e preferivel o sensor ter ainda scans por fazer
    quando o tempo acaba do que parar sozinho a meio da gravacao.
    """
    return int(math.ceil((duration_s * 1000.0) / float(delay_ms)))


def build_test_points(delays_ms, duration_s, data_type, average_count):
    """Monta a lista de pontos, um por valor de scan_time_delay."""
    points = []

    for index, delay_ms in enumerate(delays_ms, start=1):
        points.append(
            TestPoint(
                name=f"T{index:02d}_dt{delay_ms}ms_type{data_type}_avg{average_count}",
                scan_time_delay_ms=delay_ms,
                duration_s=duration_s,
                repeat_count=repeat_count_for(duration_s, delay_ms),
                expected_frequency_hz=1000.0 / float(delay_ms),
            )
        )

    return points


def make_repeat_point(point):
    """Copia de um ponto, para o repetir depois de ter reprovado."""
    return TestPoint(
        name=f"{point.name}_repeat",
        scan_time_delay_ms=point.scan_time_delay_ms,
        duration_s=point.duration_s,
        repeat_count=point.repeat_count,
        expected_frequency_hz=point.expected_frequency_hz,
        repeat_attempt=True,
    )


def make_confirmation_point(prefix, point, duration_s):
    """Versao longa de um ponto, para confirmar o limite encontrado."""
    return TestPoint(
        name=f"{prefix}_{point.scan_time_delay_ms}ms_5min",
        scan_time_delay_ms=point.scan_time_delay_ms,
        duration_s=duration_s,
        repeat_count=repeat_count_for(duration_s, point.scan_time_delay_ms),
        expected_frequency_hz=point.expected_frequency_hz,
        confirmation=True,
    )


# ---------------------------------------------------------------------------
# Processos externos
# ---------------------------------------------------------------------------
def process_still_running(process):
    return process.poll() is None


def send_process_group_signal(process, signum):
    """Sinaliza o grupo todo, nao so o processo.

    O `ros2 run` e o `ros2 bag` arrancam filhos. Sem matar o grupo inteiro,
    ficava o filho a segurar a porta serie ou o ficheiro do bag.
    """
    try:
        os.killpg(os.getpgid(process.pid), signum)
    except ProcessLookupError:
        return


def terminate_process(process, name, timeout_s=10.0):
    """Para um processo com jeito: primeiro SIGINT, depois a forca.

    O SIGINT e importante para o rosbag, que so fecha o ficheiro em condicoes
    quando o recebe. Os outros dois sinais sao rede de seguranca.
    """
    if not process_still_running(process):
        return

    send_process_group_signal(process, signal.SIGINT)
    try:
        process.wait(timeout=timeout_s)
        return
    except subprocess.TimeoutExpired:
        print(f"[WARN] {name} did not stop after SIGINT; sending SIGTERM.")

    send_process_group_signal(process, signal.SIGTERM)
    try:
        process.wait(timeout=timeout_s)
        return
    except subprocess.TimeoutExpired:
        print(f"[WARN] {name} did not stop after SIGTERM; sending SIGKILL.")
        send_process_group_signal(process, signal.SIGKILL)
        process.wait(timeout=timeout_s)


def launch_analysis_node(args, point):
    """Arranca o driver instrumentado com os parametros deste ponto.

    Os parametros vao na linha de comandos e nao no YAML, para o ficheiro de
    configuracao ficar igual ao usado no funcionamento normal.
    """
    command = [
        "ros2",
        "run",
        "mag658_driver",
        "mag658_coms_analysis",
        "--ros-args",
        "--params-file",
        args.params_file,
        "-p",
        f"scan_data_type:={args.data_type}",
        "-p",
        f"scan_average_count:={args.average_count}",
        "-p",
        f"scan_time_delay:={point.scan_time_delay_ms}",
        "-p",
        f"scan_start_delay:={args.start_delay_ms}",
        "-p",
        f"scan_repeat_count:={point.repeat_count}",
        "-p",
        f"baudrate:={args.baudrate}",
    ]
    print("[RUN] " + " ".join(command))
    return subprocess.Popen(command, start_new_session=True)


def launch_rosbag(bag_dir):
    """Grava os topicos de interesse numa pasta so deste ponto."""
    command = ["ros2", "bag", "record", "-o", str(bag_dir), "--topics", *TOPICS_TO_RECORD]
    print("[RUN] " + " ".join(command))
    return subprocess.Popen(command, start_new_session=True)


# ---------------------------------------------------------------------------
# Esperas
# ---------------------------------------------------------------------------
def wait_for_no_existing_mag_node(monitor, timeout_s=2.0):
    """Confirma que nao ha ja um driver a usar a porta serie.

    Dois nodes a falar com o mesmo sensor dao resultados sem sentido, e o
    problema so aparece muito depois, ao olhar para os numeros.
    """
    deadline = time.monotonic() + timeout_s

    while time.monotonic() < deadline:
        names = set(monitor.get_node_names())
        if "mag658_node" in names:
            return False
        rclpy.spin_once(monitor, timeout_sec=0.1)

    return True


def wait_for_diagnostics(monitor, duration_s, extra_timeout_s):
    """Deixa o ensaio correr, sempre a receber diagnosticos.

    A margem extra existe porque o sensor tem um atraso de arranque e o
    scan_repeat_count e arredondado para cima.
    """
    deadline = time.monotonic() + duration_s + extra_timeout_s

    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(monitor, timeout_sec=0.25)

    return monitor.last_diagnostics


def spin_for(monitor, duration_s):
    """Continua a receber mensagens durante um tempo, sem fazer mais nada."""
    deadline = time.monotonic() + duration_s

    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(monitor, timeout_sec=0.1)


# ---------------------------------------------------------------------------
# Avaliacao
# ---------------------------------------------------------------------------
def classify_result(point, diagnostics, min_frequency_ratio, max_gap_multiplier):
    """Decide PASS ou FAIL e diz porque.

    Sao duas familias de criterios. A primeira olha para os contadores de
    erro, que deviam estar todos a zero. A segunda olha para o
    comportamento temporal: nem intervalos grandes demais, nem frequencia
    media abaixo do que se pediu.
    """
    reasons = []

    if diagnostics is None:
        return "FAIL", ["no diagnostics received"]

    # Qualquer um destes contadores acima de zero e motivo de reprovacao.
    contadores = [
        ("lost_packets", diagnostics.lost_packets),
        ("checksum_errors", diagnostics.checksum_errors),
        ("framing_errors", diagnostics.framing_errors),
        ("duplicate_packets", diagnostics.duplicate_packets),
        ("out_of_order_packets", diagnostics.out_of_order_packets),
        ("dropped_raw_packets", diagnostics.dropped_raw_packets),
    ]
    for nome, valor in contadores:
        if valor > 0:
            reasons.append(f"{nome}={valor}")

    # Um intervalo muito maior do que o pedido significa que alguma coisa
    # bloqueou, mesmo que nao se tenha perdido nenhum pacote.
    max_gap_limit_ms = max_gap_multiplier * point.scan_time_delay_ms
    if diagnostics.max_gap_ms > max_gap_limit_ms:
        reasons.append(
            f"max_gap_ms={diagnostics.max_gap_ms:.3f}>{max_gap_limit_ms:.3f}"
        )

    # Este e o criterio que apanha o limite do sensor: a comunicacao esta
    # limpa, mas a taxa entregue fica abaixo da pedida.
    min_frequency_hz = min_frequency_ratio * point.expected_frequency_hz
    if diagnostics.mean_frequency_hz < min_frequency_hz:
        reasons.append(
            f"mean_frequency_hz={diagnostics.mean_frequency_hz:.3f}<{min_frequency_hz:.3f}"
        )

    return ("FAIL" if reasons else "PASS"), reasons


def result_from_diagnostics(point, bag_dir, diagnostics, result, reasons):
    """Junta o ponto e os contadores numa linha de resultado.

    Sem diagnosticos os contadores ficam a zero: o ensaio ja esta marcado
    como FAIL e a coluna reasons diz o que se passou.
    """
    contadores = {
        "mean_frequency_hz": 0.0,
        "loss_percent": 0.0,
        "lost_packets": 0,
        "checksum_errors": 0,
        "framing_errors": 0,
        "duplicate_packets": 0,
        "out_of_order_packets": 0,
        "dropped_raw_packets": 0,
        "max_gap_ms": 0.0,
        "autoscan_packets": 0,
        "published_packets": 0,
        "bytes_received": 0,
    }

    if diagnostics is not None:
        for campo in contadores:
            contadores[campo] = getattr(diagnostics, campo)

    return TestResult(
        name=point.name,
        bag_dir=str(bag_dir),
        scan_time_delay_ms=point.scan_time_delay_ms,
        expected_frequency_hz=point.expected_frequency_hz,
        repeat_count=point.repeat_count,
        duration_s=point.duration_s,
        result=result,
        reasons="; ".join(reasons),
        **contadores,
    )


# ---------------------------------------------------------------------------
# Ficheiros de saida
# ---------------------------------------------------------------------------
def write_json(path, data):
    with path.open("w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2, sort_keys=True)
        handle.write("\n")


def write_campaign_summary(campaign_dir, results):
    """Reescreve o resumo da campanha.

    E chamado a seguir a cada ponto e nao so no fim, para que uma campanha
    interrompida deixe na mesma um resumo do que ja correu.
    """
    if not results:
        return

    fields = list(asdict(results[0]).keys())
    csv_path = campaign_dir / "summary.csv"

    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for result in results:
            writer.writerow(asdict(result))

    write_json(campaign_dir / "summary.json", [asdict(result) for result in results])


# ---------------------------------------------------------------------------
# Um ponto de ensaio
# ---------------------------------------------------------------------------
def run_one_test(args, monitor, campaign_dir, point):
    """Corre um ponto do principio ao fim e devolve o resultado."""
    bag_dir = campaign_dir / point.name
    if bag_dir.exists():
        raise RuntimeError(f"Bag directory already exists: {bag_dir}")

    # Limpar os diagnosticos antigos, senao um ponto que falhe a arrancar
    # ficaria com os contadores do ponto anterior.
    monitor.last_diagnostics = None
    analysis_process = None
    bag_process = None

    print(
        f"\n[TEST] {point.name}: dt={point.scan_time_delay_ms} ms, "
        f"expected={point.expected_frequency_hz:.3f} Hz, "
        f"repeat_count={point.repeat_count}, duration={point.duration_s} s"
    )

    try:
        analysis_process = launch_analysis_node(args, point)
        if not monitor.wait_for_streaming_service(args.service_timeout_s):
            raise RuntimeError("Timed out waiting for /mag658/set_streaming")

        # O bag arranca antes do streaming, com uma folga, para nao perder as
        # primeiras amostras enquanto o rosbag ainda abre os ficheiros.
        bag_process = launch_rosbag(bag_dir)
        time.sleep(args.bag_startup_s)

        streaming_started, streaming_message = monitor.start_streaming_when_ready(
            args.service_timeout_s
        )
        if not streaming_started:
            raise RuntimeError(f"Failed to start streaming: {streaming_message}")

        wait_for_diagnostics(
            monitor,
            point.duration_s,
            extra_timeout_s=max(10.0, 0.1 * point.duration_s),
        )

        # Parar a aquisicao e esperar mais um pouco, para apanhar a ultima
        # mensagem de diagnosticos ja com os contadores finais.
        monitor.set_streaming(False)
        spin_for(monitor, args.settle_after_stop_s)
        diagnostics = monitor.last_diagnostics

        result, reasons = classify_result(
            point,
            diagnostics,
            min_frequency_ratio=args.min_frequency_ratio,
            max_gap_multiplier=args.max_gap_multiplier,
        )
        test_result = result_from_diagnostics(point, bag_dir, diagnostics, result, reasons)

        write_json(bag_dir.with_suffix(".summary.json"), asdict(test_result))
        print(
            f"[{test_result.result}] {point.name}: "
            f"mean={test_result.mean_frequency_hz:.3f} Hz, "
            f"loss={test_result.loss_percent:.5f}%, "
            f"lost={test_result.lost_packets}, "
            f"checksum={test_result.checksum_errors}, "
            f"framing={test_result.framing_errors}, "
            f"max_gap={test_result.max_gap_ms:.3f} ms"
        )
        if reasons:
            print("[REASONS] " + "; ".join(reasons))

        return test_result

    except Exception as exc:
        # Um ponto que rebente nao pode levar a campanha atras: fica marcado
        # como FAIL com a excecao na coluna reasons e passa-se ao seguinte.
        print(f"[FAIL] {point.name}: {exc}")
        test_result = result_from_diagnostics(
            point,
            bag_dir,
            monitor.last_diagnostics,
            "FAIL",
            [str(exc)],
        )
        write_json(bag_dir.with_suffix(".summary.json"), asdict(test_result))
        return test_result

    finally:
        # Primeiro o bag, para fechar o ficheiro enquanto o driver ainda
        # existe; depois o driver, que liberta a porta serie. A pausa no fim
        # da tempo ao sistema para largar tudo antes do proximo ponto.
        if bag_process is not None:
            terminate_process(bag_process, "rosbag")
        if analysis_process is not None:
            terminate_process(analysis_process, "mag658_coms_analysis")
        time.sleep(2.0)


def print_dry_run(points, args, campaign_dir):
    """Mostra o plano da campanha sem tocar em nada."""
    print(f"Campaign directory: {campaign_dir}")

    for point in points:
        print(
            f"{point.name}: dt={point.scan_time_delay_ms} ms, "
            f"expected={point.expected_frequency_hz:.3f} Hz, "
            f"repeat_count={point.repeat_count}, duration={point.duration_s} s"
        )

    print(f"Confirmation duration: {args.confirmation_duration_s} s")


# ---------------------------------------------------------------------------
# Campanha
# ---------------------------------------------------------------------------
def main():
    args = parse_args()

    output_root = Path(args.output_root)

    if args.dry_run:
        campaign_name = args.campaign_name
        if campaign_name is None:
            campaign_name = "mag658_freq_sweep_TIMESTAMP"
        campaign_dir = output_root / campaign_name
    else:
        campaign_dir = make_campaign_dir(output_root, args.campaign_name)

    points = build_test_points(
        args.time_delays_ms,
        args.duration_s,
        args.data_type,
        args.average_count,
    )

    if args.dry_run:
        print_dry_run(points, args, campaign_dir)
        return 0

    rclpy.init()
    monitor = SweepMonitor()
    results = []
    last_stable = None
    first_unstable = None

    try:
        if not wait_for_no_existing_mag_node(monitor):
            print(
                "[ERROR] A /mag658_node is already visible. Stop mag658_node or "
                "any previous mag658_coms_analysis before running the sweep.",
                file=sys.stderr,
            )
            return 2

        # Guardar a configuracao junto dos dados. Sem isto, daqui a uns meses
        # ninguem sabe com que parametros e que a campanha foi corrida.
        write_json(
            campaign_dir / "campaign_config.json",
            {
                "created_at": datetime.now().isoformat(timespec="seconds"),
                "topics": TOPICS_TO_RECORD,
                "params_file": args.params_file,
                "data_type": args.data_type,
                "average_count": args.average_count,
                "start_delay_ms": args.start_delay_ms,
                "baudrate": args.baudrate,
                "duration_s": args.duration_s,
                "confirmation_duration_s": args.confirmation_duration_s,
                "time_delays_ms": args.time_delays_ms,
                "min_frequency_ratio": args.min_frequency_ratio,
                "max_gap_multiplier": args.max_gap_multiplier,
            },
        )

        # Os pontos vem do mais lento para o mais rapido. Enquanto passam,
        # continua-se; ao primeiro que reprove duas vezes seguidas, para-se.
        for point in points:
            result = run_one_test(args, monitor, campaign_dir, point)
            results.append(result)
            write_campaign_summary(campaign_dir, results)

            if result.result == "PASS":
                last_stable = point
                continue

            # Uma reprovacao isolada pode ser azar. Repete-se antes de
            # concluir seja o que for.
            repeat_point = make_repeat_point(point)
            repeat_result = run_one_test(args, monitor, campaign_dir, repeat_point)
            results.append(repeat_result)
            write_campaign_summary(campaign_dir, results)

            if repeat_result.result == "FAIL":
                first_unstable = point
                break

            last_stable = point

        # Encontrado o limite, confirma-se com ensaios mais longos dos dois
        # lados da fronteira.
        if first_unstable is not None and not args.no_confirmation:
            if last_stable is not None:
                stable_point = make_confirmation_point(
                    "CONFIRM_STABLE",
                    last_stable,
                    args.confirmation_duration_s,
                )
                results.append(run_one_test(args, monitor, campaign_dir, stable_point))
                write_campaign_summary(campaign_dir, results)

            unstable_point = make_confirmation_point(
                "CONFIRM_UNSTABLE",
                first_unstable,
                args.confirmation_duration_s,
            )
            results.append(run_one_test(args, monitor, campaign_dir, unstable_point))
            write_campaign_summary(campaign_dir, results)

        print(f"\n[DONE] Campaign saved in {campaign_dir}")
        print(f"[DONE] Summary: {campaign_dir / 'summary.csv'}")
        return 0 if not first_unstable else 1

    except KeyboardInterrupt:
        # Ctrl+C a meio da campanha: guardar o que ja se sabe antes de sair.
        print(f"\n[ABORTED] Campaign interrupted. Partial data is in {campaign_dir}")
        write_campaign_summary(campaign_dir, results)
        return 130

    finally:
        try:
            monitor.destroy_node()
        finally:
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
