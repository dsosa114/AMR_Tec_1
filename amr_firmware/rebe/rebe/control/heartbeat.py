"""
1.6 Heartbeat Jetson B -> Jetson A por UDP (puerto 5005 por defecto).

Jetson B (percepción) manda un datagrama "HB <seq> <ms>" en cada ciclo de su
lazo de percepción. Jetson A lo recibe con ``HeartbeatReceiver``; si pasan más
de ``timeout_s`` sin paquete, ``stale()`` es True y el Master frena.

IMPORTANTE: llama ``HeartbeatSender.beat()`` DENTRO del lazo de percepción de
B (después de publicar cada frame), no en un proceso aparte: así el latido se
detiene también si la percepción se congela o truena, no solo si B se apaga.

La edad se mide con el reloj monotónico de A al recibir, así que el latido no
depende de que los relojes de A y B estén sincronizados.
"""
from __future__ import annotations

import socket
import threading
import time


class HeartbeatReceiver:
    def __init__(self, port: int = 5005, timeout_s: float = 0.3, host: str = "0.0.0.0",
                 allowed_ip: str | None = None):
        self.timeout_s = timeout_s
        self.allowed_ip = allowed_ip           # e.g. IP of Jetson B; None = any
        self.last_rx: float | None = None
        self.last_seq: int | None = None
        self.received = 0
        self.lost = 0
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((host, port))
        self._sock.settimeout(0.1)
        self.port = self._sock.getsockname()[1]
        self._lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="heartbeat-rx", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while self._running:
            try:
                data, addr = self._sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            if self.allowed_ip is not None and addr[0] != self.allowed_ip:
                continue
            parts = data.decode("ascii", "ignore").split()
            if not parts or parts[0] != "HB":
                continue
            now = time.monotonic()
            with self._lock:
                if len(parts) > 1 and parts[1].isdigit():
                    seq = int(parts[1])
                    if self.last_seq is not None and seq > self.last_seq + 1:
                        self.lost += seq - self.last_seq - 1
                    self.last_seq = seq
                self.last_rx = now
                self.received += 1

    def age(self) -> float | None:
        with self._lock:
            return None if self.last_rx is None else time.monotonic() - self.last_rx

    def stale(self) -> bool:
        a = self.age()
        return a is None or a > self.timeout_s

    def close(self) -> None:
        self._running = False
        try:
            self._sock.close()
        except OSError:
            pass
        self._thread.join(timeout=0.5)


class HeartbeatSender:
    """Para Jetson B: ``hb = HeartbeatSender("192.168.1.10")`` y ``hb.beat()`` por frame."""

    def __init__(self, host_a: str, port: int = 5005):
        self.addr = (host_a, port)
        self.seq = 0
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def beat(self) -> None:
        self.seq += 1
        msg = f"HB {self.seq} {int(time.time() * 1000)}".encode("ascii")
        try:
            self._sock.sendto(msg, self.addr)
        except OSError:
            pass                                # A no alcanzable: A lo detecta por silencio

    def close(self) -> None:
        self._sock.close()


if __name__ == "__main__":                      # prueba manual
    import argparse

    ap = argparse.ArgumentParser(description="Latido B -> A. En B: <IP_de_A>. En A: --escuchar")
    ap.add_argument("host_a", nargs="?", help="IP de la Jetson A (modo emisor, en B)")
    ap.add_argument("--escuchar", action="store_true", help="modo receptor (en A)")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--hz", type=float, default=20.0)
    a = ap.parse_args()
    try:
        if a.escuchar:
            rx = HeartbeatReceiver(a.port)
            print(f"escuchando latido en UDP {a.port} (Ctrl+C para parar)")
            while True:
                time.sleep(0.5)
                age = rx.age()
                print(f"recibidos={rx.received} perdidos={rx.lost} "
                      f"edad={'nunca' if age is None else f'{age*1000:.0f} ms'} "
                      f"{'OBSOLETO' if rx.stale() else 'ok'}")
        else:
            if not a.host_a:
                ap.error("falta la IP de la Jetson A (o usa --escuchar)")
            hb = HeartbeatSender(a.host_a, a.port)
            print(f"mandando latido a {a.host_a}:{a.port} a {a.hz:g} Hz (Ctrl+C para parar)")
            while True:
                hb.beat()
                time.sleep(1.0 / a.hz)
    except KeyboardInterrupt:
        pass