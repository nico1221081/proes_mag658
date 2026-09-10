#!/usr/bin/env python3
"""
Verificacao rapida da ligacao ao robo.

Liga-se a ponte TCP, fica alguns segundos a ouvir e diz se chegaram imagens
da camara e telemetria dos motores. Serve para saber onde esta o problema
antes de abrir a consola: se isto falhar, o problema esta no robo ou na rede
e nao vale a pena continuar.

Devolve 0 se as duas coisas chegaram e 1 se faltou alguma, para poder ser
usado num script.
"""
import json
import os
import socket
import time


def send_json(sock, payload):
    """Envia um objeto JSON terminado em newline, como a ponte espera."""
    sock.sendall((json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8"))


def main():
    host = os.environ.get("UAGV_ROBOT_IP", "10.202.202.70")
    port = int(os.environ.get("UAGV_ROBOT_PORT", "8765"))
    deadline = time.monotonic() + 6.0
    saw_image = False
    saw_motor_telemetry = False

    print(f"Robot TCP bridge: {host}:{port}")

    try:
        with socket.create_connection((host, port), timeout=3.0) as sock:
            sock.settimeout(1.0)
            # Comando de velocidade nula: confirma que o caminho de ida
            # funciona sem por o robo a mexer-se.
            send_json(sock, {"type": "cmd_vel", "linear": 0.0, "angular": 0.0})
            with sock.makefile("r", encoding="utf-8") as stream:
                while time.monotonic() < deadline:
                    try:
                        line = stream.readline()
                    except socket.timeout:
                        continue
                    if not line:
                        break
                    try:
                        payload = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    if payload.get("type") == "image":
                        saw_image = True
                    elif payload.get("type") == "motor_telemetry":
                        saw_motor_telemetry = True
                    # Chegaram as duas: nao vale a pena esperar mais.
                    if saw_image and saw_motor_telemetry:
                        break
    except OSError as exc:
        print(f"ERROR: cannot connect to robot TCP bridge: {exc}")
        raise SystemExit(1)

    ok = True
    if saw_image:
        print("OK camera images over TCP")
    else:
        print("MISSING camera images over TCP")
        ok = False

    if saw_motor_telemetry:
        print("OK motor telemetry over TCP")
    else:
        print("MISSING motor telemetry over TCP")
        ok = False

    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
