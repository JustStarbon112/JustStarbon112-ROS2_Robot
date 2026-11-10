#!/usr/bin/env python3
"""Forward Ubuntu dashboard telemetry through the Pi to the Windows LabVIEW host."""

from __future__ import annotations

import argparse
import socket
import threading


def pipe(source: socket.socket, destination: socket.socket) -> None:
    try:
        while True:
            chunk = source.recv(65536)
            if not chunk:
                break
            destination.sendall(chunk)
    except OSError:
        pass
    finally:
        try:
            destination.shutdown(socket.SHUT_WR)
        except OSError:
            pass


def handle(client: socket.socket, address, target: tuple[str, int]) -> None:
    try:
        upstream = socket.create_connection(target, timeout=5.0)
    except OSError as exc:
        print(f"[telemetry-proxy] target {target} unavailable: {exc}", flush=True)
        client.close()
        return
    client.settimeout(None)
    upstream.settimeout(None)
    print(f"[telemetry-proxy] {address[0]} -> {target[0]}:{target[1]}", flush=True)
    a = threading.Thread(target=pipe, args=(client, upstream), daemon=True)
    b = threading.Thread(target=pipe, args=(upstream, client), daemon=True)
    a.start()
    b.start()
    a.join()
    b.join()
    client.close()
    upstream.close()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--bind-host", default="0.0.0.0")
    parser.add_argument("--bind-port", type=int, default=5003)
    parser.add_argument("--target-host", default="192.168.137.240")
    parser.add_argument("--target-port", type=int, default=5002)
    args = parser.parse_args()
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((args.bind_host, args.bind_port))
    server.listen(8)
    print(
        f"[telemetry-proxy] listening {args.bind_host}:{args.bind_port} "
        f"-> {args.target_host}:{args.target_port}", flush=True,
    )
    while True:
        client, address = server.accept()
        threading.Thread(
            target=handle, args=(client, address, (args.target_host, args.target_port)),
            daemon=True,
        ).start()


if __name__ == "__main__":
    main()
