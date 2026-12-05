"""
1.6 Latido Jetson B -> Jetson A.

La Jetson B YA manda un datagrama JSON por cuadro de percepción a UDP 5005
(examples/jetson_vision_emisor.py, ~15 Hz, {"src": "jetson_b", "seq": ...}).
Ese mismo flujo es el latido: si pasan más de ``timeout_s`` sin paquete, la
percepción se considera obsoleta y el Master frena. No hace falta cambiar B, y
como el paquete sale del lazo de percepción, el latido también se detiene si la
percepción se congela (no solo si B se apaga).

Dos formas de usarlo en A:
    * ``HeartbeatMonitor``: el hilo que YA recibe la percepción en 5005 llama
      ``hb.feed(seq)`` por cada paquete. Es la forma correcta cuando otro
      componente tiene abierto el puerto (solo un socket recibe cada datagrama).
    * ``HeartbeatReceiver``: abre él mismo el puerto (pruebas, o si nadie más
      lo usa) y opcionalmente entrega cada JSON a ``on_packet``.

La edad se mide con el reloj monotónico de A al recibir: no depende de que
los relojes de A y B estén sincronizados.
"""
from __future__ import annotations

import json
import socket
import threading
import time


class HeartbeatMonitor:
    def __init__(self, timeout_s: float = 0.3):
        self.timeout_s = timeout_s
        self.last_rx: float | None = None
        self.last_seq: int | None = None
        self.received = 0
        self.lost = 0
        self._lock = threading.Lock()

    def feed(self, seq: int | None = None) -> None:
        """Llamar por cada paquete de percepción recibido."""
        now = time.monotonic()
        with self._lock:
            if isinstance(seq, int):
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


def packet_seq(data: bytes):
    """(es_latido, seq) para un JSON de jetson_vision_emisor o una línea 'HB <seq>'."""
    txt = data.decode("utf-8", "ignore").strip()
    if txt.startswith("{"):
        try:
            d = json.loads(txt)
        except ValueError:
            return False, None, None
        if not isinstance(d, dict) or not ("seq" in d or "src" in d):
            return False, None, None
        seq = d.get("seq")
        return True, seq if isinstance(seq, int) else None, d
    parts = txt.split()
    if parts and parts[0] == "HB":
        return True, int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else None, None
    return False, None, None


class HeartbeatReceiver(HeartbeatMonitor):
    def __init__(self, port: int = 5005, timeout_s: float = 0.3, host: str = "0.0.0.0",
                 allowed_ip: str | None = None, on_packet=None):
        super().__init__(timeout_s)
        self.allowed_ip = allowed_ip           # IP de la Jetson B; None = cualquiera
        self.on_packet = on_packet             # callback(dict) con cada JSON de percepción
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((host, port))          # falla si otro proceso ya tiene el puerto
        self._sock.settimeout(0.1)
        self.port = self._sock.getsockname()[1]
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="heartbeat-rx", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while self._running:
            try:
                data, addr = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            if self.allowed_ip is not None and addr[0] != self.allowed_ip:
                continue
            ok, seq, d = packet_seq(data)
            if not ok:
                continue
            self.feed(seq)
            if d is not None and self.on_packet is not None:
                try:
                    self.on_packet(d)
                except Exception:
                    pass

    def close(self) -> None:
        self._running = False
        try:
            self._sock.close()
        except OSError:
            pass
        self._thread.join(timeout=0.5)


class HeartbeatSender:
    """Solo para pruebas: B real ya late con jetson_vision_emisor.py."""

    def __init__(self, host_a: str, port: int = 5005):
        self.addr = (host_a, port)
        self.seq = 0
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def beat(self) -> None:
        self.seq += 1
        try:
            self._sock.sendto(f"HB {self.seq} {int(time.time() * 1000)}".encode("ascii"), self.addr)
        except OSError:
            pass

    def close(self) -> None:
        self._sock.close()


if __name__ == "__main__":                      # prueba manual
    import argparse

    ap = argparse.ArgumentParser(description="Latido B -> A. En A: --escuchar. Emisor de prueba: <IP_de_A>")
    ap.add_argument("host_a", nargs="?", help="IP de la Jetson A (emisor de prueba)")
    ap.add_argument("--escuchar", action="store_true", help="modo receptor (en A)")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--hz", type=float, default=15.0)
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
            print(f"mandando latido de prueba a {a.host_a}:{a.port} a {a.hz:g} Hz (Ctrl+C para parar)")
            while True:
                hb.beat()
                time.sleep(1.0 / a.hz)
    except KeyboardInterrupt:
        pass