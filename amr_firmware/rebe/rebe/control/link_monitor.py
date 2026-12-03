"""
Link monitor (Fase 1 sin CAN): verifica, desde la Jetson, que el Interpreter
(Feather RP2040) ejecuta lo que se le manda, usando SOLO la telemetría JSON que
el firmware ya publica por USB serie (~20 Hz, un objeto JSON por línea).

Campos que se usan (formato observado en feather_muestra.txt):
    t            reloj del Feather en ms
    modo         "SERIAL" o RC
    tx.dir/brk/vel/en/emg   lo que el Feather está aplicando (eco del comando)
    fb.dir.v / fb.dir.edad  volante medido (%) y su antigüedad en ms
    fb.brk.v / fb.brk.edad  freno medido (%) y su antigüedad en ms

Verificaciones (cada una debe persistir un tiempo antes de marcar falla):
    1.4 latido      sin telemetría válida por más de ``heartbeat_s``
    1.3 eco         tx difiere de lo enviado por más de ``echo_tol`` puntos
                    durante más de ``echo_s``; también tx.emg=1 o modo≠SERIAL
                    sin que la Jetson lo haya pedido
    1.5 servo       fb difiere de tx por más de ``servo_tol`` puntos durante
                    más de ``servo_s``, o el fb de ese canal está viejo
    1.8 bitácora    JSONL opcional con comando, telemetría y tiempos

Los umbrales son valores iniciales: ajustarlos con la bitácora.
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, field


@dataclass
class LinkParams:
    enabled: bool = True
    open_timeout_s: float = 1.0     # open(): esperar la primera telemetría
    tel_period_ms: int = 50         # open() manda "TEL <ms>" (firmware v3.x, 20-5000)
    heartbeat_s: float = 0.3        # 1.4: la telemetría llega cada ~50 ms
    echo_tol: float = 3.0           # 1.3: puntos porcentuales
    echo_s: float = 0.25            # 1.3: ~5 periodos de telemetría
    servo_tol: float = 10.0         # 1.5: puntos porcentuales
    servo_s: float = 0.5            # 1.5: sin AVANZAR hacia el comando durante este tiempo
    servo_progress: float = 2.0     # 1.5: puntos que debe acercarse para contar como avance
                                    #      (el servo real se mueve ~30-35 %/s: un escalón de 40
                                    #      puntos tarda >1 s y NO es un servo trabado)
    fb_stale_ms: float = 300.0      # 1.5: fb más viejo que esto = sin medición
    servo_channels: tuple = ("dir", "brk")   # fb.vel hoy no se actualiza
    log_path: str | None = None     # 1.8: bitácora JSONL (None = apagada)


# canal de telemetría -> atributo de ActuatorCommand
ECHO_MAP = {"dir": "steer_pct", "brk": "brake_pct", "vel": "throttle_pct", "en": "enable"}


def parse_line(line: str) -> dict | None:
    """Devuelve el JSON de telemetría o None si la línea no es telemetría."""
    line = line.strip()
    if not line.startswith("{"):
        return None
    try:
        d = json.loads(line)
    except ValueError:
        return None
    if not isinstance(d, dict) or "t" not in d or not isinstance(d.get("tx"), dict):
        return None
    return d


class _Timer:
    """Mide cuánto lleva una condición siendo verdadera."""

    def __init__(self) -> None:
        self.since: float | None = None

    def hold(self, cond: bool, now: float) -> float:
        if not cond:
            self.since = None
            return 0.0
        if self.since is None:
            self.since = now
        return now - self.since


@dataclass
class LinkMonitor:
    p: LinkParams = field(default_factory=LinkParams)

    def __post_init__(self) -> None:
        self.last: dict | None = None
        self.last_rx: float | None = None
        self.n_rx = 0
        self._timers: dict[str, _Timer] = {}
        self._best: dict[str, float] = {}       # 1.5: menor error visto en el escalón actual
        self._best_tx: dict[str, float] = {}
        self._log = open(self.p.log_path, "a", encoding="utf-8") if self.p.log_path else None

    # ----------------------------------------------------------- entradas
    def on_telemetry(self, tel: dict, now: float) -> None:
        self.last = tel
        self.last_rx = now
        self.n_rx += 1

    def reset(self) -> None:
        """Llamar desde clear_fault(): reinicia los temporizadores."""
        self._timers.clear()
        self._best.clear()
        self._best_tx.clear()

    # ----------------------------------------------------------- verificación
    def _t(self, name: str) -> _Timer:
        return self._timers.setdefault(name, _Timer())

    def check(self, sent, emergency: bool, now: float) -> str | None:
        """Devuelve la descripción de la falla o None.

        sent      último ActuatorCommand enviado (None si aún no hay comando)
        emergency True si la Jetson está mandando paro (210=1)
        """
        p = self.p
        if self.last_rx is None or now - self.last_rx > p.heartbeat_s:
            age = None if self.last_rx is None else now - self.last_rx
            return f"latido: sin telemetría del Feather ({'nunca' if age is None else f'{age:.2f} s'})"
        if sent is None or emergency:
            for k in list(self._timers):
                self._timers[k].since = None
            return None

        tel = self.last
        tx = tel.get("tx", {})

        # 1.3 modo y emergencia no pedidos
        if self._t("modo").hold(tel.get("modo") != "SERIAL", now) > p.echo_s:
            return f"eco: el Feather no está en modo SERIAL (modo={tel.get('modo')!r}, ¿override RC?)"
        if self._t("emg").hold(int(tx.get("emg", 0)) != 0, now) > p.echo_s:
            # firmware v3.2+ dice por qué
            wd = tel.get("wd") or {}
            if wd.get("disp"):
                return (f"Feather: watchdog serial disparado (sin comandos > {wd.get('ms', 250)} ms); "
                        "se limpia con clear_fault()")
            if tel.get("sinRadio"):
                return "Feather: radio RC perdido en modo SERIAL (control apagado, sin batería o fuera de alcance)"
            return "eco: el Feather está en emergencia (tx.emg=1) sin que la Jetson la pidiera"

        # 1.3 eco del comando
        for ch, attr in ECHO_MAP.items():
            want = float(int(getattr(sent, attr, 0)))
            got = tx.get(ch)
            bad = got is None or abs(float(got) - want) > p.echo_tol
            if self._t("eco_" + ch).hold(bad, now) > p.echo_s:
                return f"eco: tx.{ch}={got} pero se envió {want:g}"

        # 1.5 servo trabado / medición vieja
        fb = tel.get("fb", {})
        for ch in p.servo_channels:
            f = fb.get(ch) or {}
            v, edad = f.get("v"), f.get("edad", -1)
            stale = v is None or edad is None or edad < 0 or edad > p.fb_stale_ms
            if self._t("viejo_" + ch).hold(stale, now) > p.servo_s:
                return f"servo: fb.{ch} sin medición reciente (edad={edad} ms)"
            if stale or tx.get(ch) is None:
                self._t("servo_" + ch).hold(False, now)
                continue
            err = abs(float(v) - float(tx[ch]))
            tm = self._t("servo_" + ch)
            if err <= p.servo_tol:
                tm.hold(False, now)
                self._best.pop(ch, None)
                continue
            # mientras el error siga bajando, el servo va en camino: se reinicia el tiempo
            best = self._best.get(ch)
            if best is None or err < best - p.servo_progress or tx[ch] != self._best_tx.get(ch):
                self._best[ch], self._best_tx[ch] = err, tx[ch]
                tm.since = now
            if tm.hold(True, now) > p.servo_s:
                return (f"servo: fb.{ch}={v} vs tx.{ch}={tx[ch]} (error {err:g} > {p.servo_tol:g} "
                        f"sin avanzar en {p.servo_s:g} s)")
        return None

    # ----------------------------------------------------------- 1.8 bitácora
    def log(self, now: float, sent, emergency: bool, fault: str | None, tel: dict | None) -> None:
        if self._log is None:
            return
        rec = {
            "host_mono": round(now, 4),
            "host_wall": round(time.time(), 4),
            "sent": None if sent is None else {a: getattr(sent, a, None) for a in ECHO_MAP.values()},
            "emergency": emergency,
            "fault": fault,
            "tel": tel,
        }
        self._log.write(json.dumps(rec, separators=(",", ":")) + "\n")

    def log_text(self, now: float, line: str) -> None:
        """Respuestas de texto del Feather (OK MODE SERIAL, ERR ..., WD ...)."""
        if self._log is not None:
            self._log.write(json.dumps({"host_mono": round(now, 4), "texto": line[:200]},
                                       ensure_ascii=False) + "\n")

    def close(self) -> None:
        if self._log is not None:
            self._log.close()
            self._log = None