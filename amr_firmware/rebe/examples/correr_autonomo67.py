#!/usr/bin/env python3
"""
PROGRAMA AUTÓNOMO DE UN SOLO COMANDO — AMR TEC 1 (prueba final 67)
==================================================================
Corre en el JETSON A (Orin Nano). Todo en una sola máquina:

    VLP-16 ──Ethernet (UDP 2368, sin ROS)──┐
    ZED 2i ──USB 3.0 (emisor de visión)────┤──> JETSON A ──USB──> Feather (Intérprete v3.1)
    Feather ─USB (encoder + IMU por CAN)───┘        │                 └─CAN─> dirección / freno / motor
                                                    └──UDP──> laptop (monitor_laptop.py)

    Sistema: EKF + fusión cámara/LiDAR + lattice de dos carriles + MPC (rebe).

MODOS
    --modo simulacion   Sin hardware: auto, conos, LiDAR y cámara simulados. Sirve para
                        revisar el programa y la carga del Orin Nano en el escritorio.
    --modo sombra       El operador maneja con el RC (CH4 en RC). El sistema corre con los
                        sensores reales y registra lo que HABRÍA mandado. Nunca manda comandos.
    --modo real         El sistema maneja (CH4 en SERIAL, -100). Operador con el hombre
                        muerto (CH3/CH5) en la mano y acompañante junto a los botones de paro.

USO
    python3 examples/correr_autonomo67.py --modo simulacion
    python3 examples/correr_autonomo67.py --modo sombra
    python3 examples/correr_autonomo67.py --modo real --sin-watchdog-acepto
    opciones: --distancia 60       detenerse solo después de recorrer 60 m (0 = sin límite)
              --duracion 300       tiempo máximo [s]
              --v-crucero 0.8      velocidad del planeador [m/s]
              --monitor 192.168.1.7  IP de la laptop (estado por UDP 5010, cámara 5011)
              --sin-camara         solo LiDAR
              --emisor-externo     el emisor de visión ya está corriendo en otra terminal
              --escenario rebase|recto   (simulación) con o sin obstáculo en el carril derecho

DURANTE LA CORRIDA (escribe la letra y Enter)
    p   parar: frena suave hasta detenerse y termina
    r   rearmar después de un paro físico / percepción perdida (cuando ya es seguro)
    q   salir de inmediato (paro de emergencia)
    Ctrl+C = paro de emergencia.

ANTES DE --modo real (ver la lista que imprime la verificación)
    * Feather con v3.1 (sin watchdog): la protección si la Jetson se congela es SOLO el
      hombre muerto del RC.
    * Encoder midiendo (con pulsos = 0 el detector de paro físico frena el auto).
    * Calibración de sensores hecha (examples/calibrar_sensores.py) y pegada en
      examples/prueba_sombra.py (CAMARA_* y LIDAR_*): este programa la toma de ahí.
    * Una corrida en --modo sombra por la pista sin avisos raros.

SALIDA: autonomo_logs/<fecha>_<modo>/
    raw.jsonl     sensores, cámara y LiDAR (compatible con prueba_sombra_rc.py --replay)
    pasos.csv     estado y comandos a 10 Hz
    eventos.json  CRUISE/EVADE/STOP, paros, avisos
    enlace.jsonl  bitácora del enlace con el Feather (solo --modo real)
    emisor.log    salida del emisor de visión
    resumen.json  distancia, tiempos, errores, tasas de sensores
"""
# =============================================================================
# CONFIGURACIÓN
# =============================================================================
PUERTO_FEATHER = "/dev/interprete"     # alias udev del Feather (o /dev/ttyACM0)
IP_MONITOR = "192.168.1.7"             # laptop
PUERTO_MONITOR = 5010                  # estado (JSON)
MONITOR_HZ = 5.0
PUERTO_CAMARA = 5005                   # emisor de visión -> este programa
TIMEOUT_LIDAR_S = 0.5                  # sin vueltas del LiDAR más que esto -> frenar (latido)
CAMARA_VIGENCIA_S = 1.0                # sin cámara más que esto -> aviso (sigue con LiDAR)
DEADLINE_HW_S = 0.3                    # el master debe mandar comando cada < 0.3 s (Orin Nano)
VERIFICACION_S = 3.0                   # segundos de datos para la verificación previa
CARPETA_SALIDA = "autonomo_logs"
CH4_SERIAL_MAX, CH4_RC_MIN, CH4_RC_MAX = -50, -40, 40     # igual que el firmware
SBUS_ALTO = 1500

# =============================================================================
import argparse
import csv
import json
import math
import queue
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI))
sys.path.insert(0, str(AQUI.parent))
import prueba_sombra as ps                                                    # noqa: E402
import prueba_sombra_rc as psrc                                               # noqa: E402
from rebe.control import MasterController                                    # noqa: E402
from rebe.control.hardware import HardwareInterface, InterpreterSerial       # noqa: E402
from rebe.control.link_monitor import LinkParams                             # noqa: E402
from rebe.control.mapping import ActuatorMapper                              # noqa: E402
from rebe.frenet import D, DELTA, EPSI, S, V, vehicle_local_pose, wrap_angle  # noqa: E402
from rebe.perception import CONE, OBSTACLE                                   # noqa: E402


class Latido:
    """Edad del último barrido del LiDAR; el Master frena si .stale() (igual que HeartbeatMonitor)."""
    def __init__(self, timeout_s):
        self.timeout_s, self.last = timeout_s, None

    def feed(self, seq=None):
        self.last = time.monotonic()

    def age(self):
        return None if self.last is None else time.monotonic() - self.last

    def stale(self):
        a = self.age()
        return a is None or a > self.timeout_s


# =============================================================================
# Marco del punto de arranque (para el monitor y el resumen; sobrevive a las vueltas)
# =============================================================================
def instalar_marco(m):
    m._marco = (0.0, 0.0, 0.0)
    reset_original = m.ekf.reset_frame

    def reset_con_registro(s0=None, d0=0.0, new_path=None):
        s0v = float(m.ekf.x[0]) if s0 is None else float(s0)
        xo, yo, po = m.path.to_local(s0v, d0)
        X, Y, P_ = m._marco
        c, s = math.cos(P_), math.sin(P_)
        m._marco = (X + c * float(xo) - s * float(yo), Y + s * float(xo) + c * float(yo), P_ + float(po))
        return reset_original(s0, d0, new_path)
    m.ekf.reset_frame = reset_con_registro


def a_arranque(m, xl, yl):
    X, Y, P_ = m._marco
    c, s = math.cos(P_), math.sin(P_)
    xl, yl = np.asarray(xl, float), np.asarray(yl, float)
    return X + c * xl - s * yl, Y + s * xl + c * yl


def pose_arranque(m):
    xl, yl, pl = vehicle_local_pose(m.ekf.x, m.path)
    x, y = a_arranque(m, xl, yl)
    return float(x), float(y), float(m._marco[2] + pl)


class MasterReal(MasterController):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        instalar_marco(self)


class MasterSombra(psrc.MasterSombraRC):
    """Shadow: el EKF usa lo que el RC está aplicando (tx del Feather). El marco de
    arranque ya lo lleva ps.MasterSombra (mismo atributo _marco)."""


# =============================================================================
# Feather
# =============================================================================
class FeatherSoloLectura(InterpreterSerial):
    """Abre el puerto, pide telemetría y SOLO lee. Nunca manda comandos de movimiento."""

    def __init__(self, params):
        super().__init__(params, install_handlers=False, link_params=LinkParams(enabled=False))
        self.enviados = 0
        self.ultimo = None

    def open(self):
        import serial
        self._ser = serial.Serial(self.p.port, self.p.baud, timeout=0, exclusive=True)
        self._write("TEL 50")                 # solo telemetría (funciona en cualquier modo)
        self._running = True
        self._thread = threading.Thread(target=self._leer, name="feather-ro", daemon=True)
        self._thread.start()

    def _leer(self):
        while self._running:
            with self._lock:
                self._drain()
            time.sleep(0.01)

    def send(self, cmd):
        self.ultimo = cmd
        self.enviados += 1                    # contado, NUNCA transmitido

    def emergency_stop(self):
        pass

    def close(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._ser is not None:
            self._ser.close()
            self._ser = None


def telemetria(hw):
    if hasattr(hw, "telemetria"):
        return hw.telemetria()
    with hw._lock:
        return hw.telemetry, hw.telemetry_rx


# =============================================================================
# Simulación (sin hardware): auto + Feather + LiDAR + cámara
# =============================================================================
class MundoSimulado(HardwareInterface):
    def __init__(self, P, escenario):
        from rebe.sim import SimConfig, VehicleSim, WorldObject, cone_corridor
        rw = getattr(P.planner, "road_width", 0.0)
        half = 0.5 * rw if rw > 0 else 3.5
        objs = cone_corridor(half_width=half, x_from=-6.0, x_to=160.0, spacing=3.0)
        if escenario == "rebase":
            objs.append(WorldObject(35.0, -0.25 * 2 * half, 0.4, OBSTACLE))
        cfg = SimConfig(lidar_fov_half_angle=math.pi, lidar_range=20.0, fov_range=15.0)
        y0 = -0.5 * half if getattr(P.planner, "two_lanes", False) else 0.0
        self.sim = VehicleSim(P, objs, (0.0, y0, 0.0), cfg)
        self.P = P
        self.lock = threading.Lock()
        self.t0 = time.monotonic()
        self.seq = 0
        self.dist = 0.0
        self.ultimo = ActuatorMapper.safe_stop()
        self._run = True
        threading.Thread(target=self._bucle, daemon=True, name="sim").start()

    def _bucle(self):
        while self._run:
            objetivo = time.monotonic() - self.t0
            with self.lock:
                while self.sim.t < objetivo:
                    v0 = self.sim.v
                    self.sim.step()
                    self.dist += v0 * self.sim.cfg.dt
            time.sleep(0.002)

    # --- HardwareInterface
    def open(self):
        pass

    def send(self, cmd):
        with self.lock:
            self.ultimo = cmd
            self.sim.apply(cmd)

    def emergency_stop(self):
        self.send(ActuatorMapper.safe_stop())

    def close(self):
        self._run = False

    def read_feedback(self):
        tel, t_rx = self.telemetria()
        return {"t_feather_ms": tel["t"], "age_s": 0.0, "mode": "SERIAL",
                "steer_meas_pct": tel["fb"]["dir"]["v"], "brake_meas_pct": tel["fb"]["brk"]["v"],
                "applied": {}, "fault": None, "raw": tel}

    # --- lo mismo que manda el Feather
    def telemetria(self):
        with self.lock:
            s, c = self.sim, self.ultimo
            t_ms = 50 * int(s.t * 20.0)         # como el Feather: una muestra nueva cada 50 ms
            self.seq = (self.seq + 1) % 256
            pulsos = int(ps.SIGNO_ENCODER * self.dist * ps.PULSOS_POR_REV * ps.RELACION_ENGRANES
                         / (2 * math.pi * ps.RADIO_RUEDA))
            yaw_deg = math.degrees(ps.SIGNO_YAW * s.psi) % 360.0
            gz = math.degrees(ps.SIGNO_GYRO_Z * s.yaw_rate)
            dir_pct = int(round(ActuatorMapper(self.P.mapping, self.P.vehicle).steer_pct(s.delta)))
        tel = {"t": t_ms, "modo": "SERIAL", "usb": 1,
               "radio": {"vivo": 1, "fs": 0, "edad": 5, "ch": [992, 992, 172, 172, 1811, 172, 992] + [992] * 9},
               "rc": {"dir": 50, "vel": 0, "brk": 0, "en": 1, "rev": 0, "hg": 0, "lock": 0},
               "tx": {"dir": c.steer_pct, "emg": 0, "emgdir": 0, "brk": c.brake_pct, "vel": c.throttle_pct,
                      "en": c.enable, "rev": 0, "hg": 0},
               "fb": {"dir": {"v": dir_pct, "edad": 10, "n": t_ms}, "brk": {"v": c.brake_pct, "edad": 10, "n": t_ms},
                      "vel": {"v": c.throttle_pct, "edad": 10, "n": t_ms}, "rele": {"v": 1, "edad": 10, "n": 1},
                      "rev": {"v": 0, "edad": 10, "n": t_ms}},
               "sens": {"edad": 20, "seq": self.seq, "perdidos": 0, "ts": t_ms, "pulsos": pulsos,
                        "dist": 0.0, "vel": 0.0, "yaw": yaw_deg, "gx": 0.0, "gy": 0.0, "gz": gz,
                        "cal": {"sys": 3, "gyr": 3, "acc": 3, "mag": 3}},
               "can": {"ok": 1, "rx": t_ms, "tx": t_ms, "txerr": 0}}
        return tel, t_ms

    def percepcion(self):
        """(cámara en marco de la cámara, LiDAR en marco del LiDAR) como los mandan los sensores."""
        with self.lock:
            cam, lid = self.sim._perception()          # marco del auto
        ce, le = psrc.extrinsecos()[:2]

        def a_sensor(e, xb, yb):
            dx, dy = xb - e.x, yb - e.y
            c, s = math.cos(e.yaw), math.sin(e.yaw)
            return c * dx + s * dy, -s * dx + c * dy
        lj = []
        for l in lid:
            x, y = a_sensor(le, l.x, l.y)
            lj.append({"x": x, "y": y, "extent": l.extent, "n": l.n_points})
        cj = []
        for c in cam:
            r = c.range if c.range is not None else 10.0
            x, y = a_sensor(ce, r * math.cos(c.bearing), r * math.sin(c.bearing))
            cj.append({"bearing": math.atan2(y, x), "label": c.label, "confidence": c.confidence,
                       "range": math.hypot(x, y)})
        return cj, lj


def hilo_sim_percepcion(cola, t0, alto, mundo, con_camara):
    k = 0
    while not alto.is_set():
        cam, lid = mundo.percepcion()
        t = time.monotonic() - t0
        cola.put((t, "lidar", {"lidar": lid}))
        if con_camara:
            cola.put((t, "camara", {"camera": cam, "latency": 0.03, "seq": k, "src": "sim"}))
        k += 1
        time.sleep(0.1)


# =============================================================================
# Sesión: alimenta al Master, registra y calcula tasas
# =============================================================================
class Sesion:
    def __init__(self, P, master, hw, salida, modo, con_camara):
        self.P, self.m, self.hw, self.modo, self.con_camara = P, master, hw, modo, con_camara
        cam_ext, lid_ext, _ = psrc.extrinsecos()
        master.fusion.cam, master.fusion.lid = cam_ext, lid_ext
        master.fusion.p.max_dt = psrc.MAX_DT_CAMARA_LIDAR
        self.hb = Latido(TIMEOUT_LIDAR_S)
        self.salida = salida
        salida.mkdir(parents=True, exist_ok=True)
        self.raw = open(salida / "raw.jsonl", "w")
        self.csv_f = open(salida / "pasos.csv", "w", newline="")
        self.csv = csv.writer(self.csv_f)
        self.csv.writerow(["t", "estado", "mpc", "s", "d", "e_psi", "v", "delta", "std_d", "dir_pct",
                           "freno_pct", "acel_pct", "d_f", "x", "y", "psi", "odometro", "paso_ms",
                           "v_encoder", "falla"])
        self._enc_prev = None
        self._t_quieto = None
        self._ts_sens = None
        self._t_tel = None
        self.v_enc = 0.0
        self.v_vo = 0.0
        self.pulsos_vistos = set()
        self.cal = {}
        self.usar_heading = ps.USAR_HEADING_IMU
        self._cam_ultimo = None
        self.t_cam = -math.inf
        self.t_lidar = -math.inf
        self.tasas = {k: deque(maxlen=200) for k in ("lidar", "camara", "sensores", "control", "vo")}
        self.usar_encoder = True          # False (--sin-encoder): la velocidad viene de la odometría visual
        self.n_conos_lidar = 0
        self.odometro = 0.0
        self.pasos_ms = deque(maxlen=600)
        self.avisos = []
        self._aviso_cam = False

    # ------------------------------------------------------------ entradas
    def tasa(self, k, ahora, ventana=2.0):
        return sum(1 for x in self.tasas[k] if ahora - x <= ventana) / ventana

    def _raw(self, t, src, data):
        self.raw.write(json.dumps({"t": round(t, 4), "src": src, "data": data}) + "\n")

    def leer_feather(self, t):
        """Toma la telemetría más nueva del Feather: encoder, giroscopio, rumbo y (sombra) el RC."""
        tel, t_rx = telemetria(self.hw)
        if tel is None or t_rx == self._t_tel:
            return tel
        self._t_tel = t_rx
        m = self.m
        if isinstance(m, MasterSombra):                 # el humano maneja: entrada = lo aplicado
            tx = tel.get("tx", {})
            if all(k in tx for k in ("dir", "brk", "vel")):
                d_, a_ = m.mapper.inverse(tx["dir"], tx["brk"], tx["vel"], float(m.ekf.x[V]),
                                          tx.get("en", 1), tx.get("emg", 0))
                m.rc_cmd = (d_, a_, t)
        s = tel.get("sens") or {}
        if "pulsos" not in s or s.get("ts") == self._ts_sens or (s.get("edad", 999) or 999) > 500:
            return tel
        self._ts_sens = s.get("ts")
        self.tasas["sensores"].append(t)
        self.cal = s.get("cal") or {}
        self.pulsos_vistos.add(int(s["pulsos"]))
        d = {"pulsos": s["pulsos"], "timestamp": s["ts"], "gz": s.get("gz", 0.0), "yaw": s.get("yaw", 0.0)}
        self._raw(t, "sensores", d)
        tm = max(t, m.ekf.t)
        p, ts = float(d["pulsos"]), float(d["timestamp"])
        if self._enc_prev is not None:
            dt = (ts - self._enc_prev[1]) / 1000.0
            if dt > 0:
                self.v_enc = (ps.SIGNO_ENCODER * (p - self._enc_prev[0]) * 2 * math.pi * ps.RADIO_RUEDA
                              / (ps.PULSOS_POR_REV * ps.RELACION_ENGRANES) / dt)
                if self.usar_encoder:
                    m.on_encoder(self.v_enc, tm)
        self._enc_prev = (p, ts)
        m.on_gyro(ps.SIGNO_GYRO_Z * math.radians(float(d["gz"])), tm)
        if self.usar_heading and self.cal.get("mag", 0) >= 2:
            m.on_imu_heading(float(wrap_angle(ps.SIGNO_YAW * math.radians(float(d["yaw"])))), tm)
        if not self.usar_encoder:
            return tel
        if abs(self.v_enc) < 0.01:
            self._t_quieto = t if self._t_quieto is None else self._t_quieto
            if t - self._t_quieto > 0.5:
                m.on_measurement("zupt", 0.0, tm)
        else:
            self._t_quieto = None
        return tel

    def evento(self, t, src, datos):
        m = self.m
        if src == "camara":
            self._raw(t, "camara", datos)
            self.tasas["camara"].append(t)
            self.t_cam = t
            lat = float(datos.get("latency", 0.0))
            tc = max(t - lat, m.ekf.t)
            cam, _ = ps.percepcion_desde_json({"camera": datos.get("camera", [])}, tc)
            self._cam_ultimo = (tc, cam)
            if "vo" in datos:
                m.on_visual_odometry(float(datos["vo"]["v"]), float(datos["vo"]["w"]), tc)
        elif src == "extrinsecos":                       # posición de sensores tomada del TF (URDF)
            from rebe.frenet import Extrinsics
            m.fusion.cam = Extrinsics(*datos["cam"])
            m.fusion.lid = Extrinsics(*datos["lid"])
            self._raw(t, "extrinsecos", datos)
        elif src == "vo":                                # odometría visual de la ZED (tópico odom)
            self._raw(t, "vo", datos)
            self.tasas["vo"].append(t)
            self.v_vo = float(datos["v"])
            m.on_visual_odometry(float(datos["v"]), float(datos["w"]), max(t, m.ekf.t))
        elif src == "lidar":
            self._raw(t, "lidar", datos)
            self.tasas["lidar"].append(t)
            self.t_lidar = t
            self.hb.feed()
            tl = max(t - float(datos.get("latency", 0.0)), m.ekf.t)
            _, lid = ps.percepcion_desde_json({"lidar": datos.get("lidar", [])}, tl)
            lo, hi = m.fusion.p.cone_extent
            self.n_conos_lidar = sum(1 for l in lid if lo <= l.extent <= hi)
            cam = []
            if self._cam_ultimo is not None and abs(self._cam_ultimo[0] - tl) <= psrc.MAX_DT_CAMARA_LIDAR:
                cam = list(self._cam_ultimo[1])
                for c in cam:
                    c.t = tl
            m.on_perception(cam, lid, tl)

    # ------------------------------------------------------------ control
    def paso(self, t):
        m = self.m
        t0 = time.perf_counter()
        st = m.step(max(t, m.ekf.t))
        ms = 1e3 * (time.perf_counter() - t0)
        self.pasos_ms.append(ms)
        self.tasas["control"].append(t)
        del m.log[:-20]                                  # memoria acotada (el detector usa el último)
        self.odometro += max(float(st.x[V]), 0.0) / self.P.rates.control
        if self.con_camara and t - self.t_cam > CAMARA_VIGENCIA_S and t > 5.0:
            if not self._aviso_cam:
                m.events.append((t, "camara_perdida_sigue_con_lidar"))
                self._aviso_cam = True
        else:
            self._aviso_cam = False
        self.escribir_paso(st, ms)
        return st

    def escribir_paso(self, st, ms):
        c, x, sd = st.cmd, st.x, st.std
        px, py, pp = pose_arranque(self.m)
        falla = getattr(self.hw, "fault", None) or ""
        self.csv.writerow([f"{st.t:.3f}", st.state, st.mpc_status, *(f"{v:.4f}" for v in x[:5]),
                           f"{sd[1]:.4f}", c.steer_pct, c.brake_pct, c.throttle_pct,
                           "" if st.d_f is None else f"{st.d_f:.3f}", f"{px:.3f}", f"{py:.3f}", f"{pp:.4f}",
                           f"{self.odometro:.2f}", f"{ms:.1f}", f"{self.v_enc:.3f}", falla])

    def cerrar(self, extra):
        self.raw.close()
        self.csv_f.close()
        ev = [[v.tolist() if isinstance(v, np.ndarray) else v for v in e] for e in self.m.events]
        (self.salida / "eventos.json").write_text(json.dumps(ev, indent=1, default=str))
        pm = np.array(self.pasos_ms) if self.pasos_ms else np.zeros(1)
        res = {"modo": self.modo, "odometro_m": round(self.odometro, 2),
               "paso_ms_mediana": round(float(np.median(pm)), 1),
               "paso_ms_p95": round(float(np.percentile(pm, 95)), 1),
               "paso_ms_max": round(float(pm.max()), 1),
               "eventos": len(self.m.events), **extra}
        (self.salida / "resumen.json").write_text(json.dumps(res, indent=1, default=str))
        return res


# =============================================================================
# Verificación previa
# =============================================================================
def ch_pct(v):
    return (int(v) - 172) * 200.0 / (1811 - 172) - 100.0


def verificar(ses, modo, args, ahora):
    """Lista de (nombre, ok, detalle, critico)."""
    r = []
    tel, t_rx = telemetria(ses.hw)
    real = modo == "real"
    if tel is None:
        return [("Feather: telemetría", False, f"nada en {PUERTO_FEATHER}", True)]
    edad = 0.0 if modo == "simulacion" else time.monotonic() - (t_rx or 0)
    r.append(("Feather: telemetría", edad < 0.5, f"última hace {edad:.2f} s", True))
    if real:
        r.append(("Firmware sin watchdog (v3.1)", "wd" in tel or args.sin_watchdog_acepto,
                  "v3.2+ con watchdog" if "wd" in tel else
                  "v3.1: si la Jetson se congela solo protege el hombre muerto (--sin-watchdog-acepto)", True))
    rad = tel.get("radio") or {}
    ch = rad.get("ch") or [0] * 16
    r.append(("Radio vivo", bool(rad.get("vivo")) and not rad.get("fs"), f"vivo={rad.get('vivo')} fs={rad.get('fs')}",
              modo != "simulacion"))
    c4 = ch_pct(ch[3]) if len(ch) > 3 else 0
    if real:
        r.append(("CH4 en SERIAL (-100)", c4 <= CH4_SERIAL_MAX, f"CH4 = {c4:+.0f} %", True))
        dm = len(ch) > 4 and ch[2] <= SBUS_ALTO and ch[4] > SBUS_ALTO
        r.append(("Hombre muerto (CH3 sostenido, CH5 enable)", dm, f"CH3={ch[2]} CH5={ch[4]}", True))
    elif modo == "sombra":
        r.append(("CH4 en RC (centro)", CH4_RC_MIN <= c4 <= CH4_RC_MAX, f"CH4 = {c4:+.0f} %", False))
    fb = tel.get("fb") or {}

    def fresco(k, lim):
        e = (fb.get(k) or {}).get("edad", -1)
        return e is not None and 0 <= e <= lim, e
    for nombre, k, lim, crit in (("Nodo dirección responde", "dir", 300, True),
                                 ("Nodo freno responde", "brk", 300, True),
                                 ("Nodo motor responde", "vel", 500, real)):
        ok, e = fresco(k, lim)
        r.append((nombre, ok, f"edad {e} ms", crit))
    s = tel.get("sens") or {}
    es = s.get("edad")
    r.append(("Placa de sensores (encoder + IMU)",
              es is not None and 0 <= es <= 300 and ses.tasa("sensores", ahora) > 5,
              f"edad {s.get('edad')} ms, {ses.tasa('sensores', ahora):.0f} Hz", True))
    if ses.usar_encoder:
        enc_ok = len(ses.pulsos_vistos) > 1 or (s.get("pulsos", 0) or 0) != 0
        r.append(("Encoder ha contado", enc_ok or modo == "simulacion",
                  f"pulsos={s.get('pulsos')}" + ("" if enc_ok else
                                                 " (nunca ha contado: empuja el auto unos cm para probar)"), real))
        if real:
            r.append(("Auto quieto", abs(ses.v_enc) < 0.05, f"v encoder {ses.v_enc:+.2f} m/s", True))
    else:
        fv = ses.tasa("vo", ahora)
        r.append(("Encoder", True, "ignorado (--sin-encoder): velocidad = odometría visual de la ZED", False))
        r.append(("Odometría visual ZED", fv >= 5, f"{fv:.1f} Hz (sin encoder es la única medida de velocidad)",
                  real))
        if real:
            r.append(("Auto quieto", abs(ses.v_vo) < 0.05, f"v odometría visual {ses.v_vo:+.2f} m/s", True))
    cal = ses.cal or (s.get("cal") or {})
    r.append(("IMU giroscopio calibrado", cal.get("gyr", 0) >= 2, f"cal {cal}", False))
    r.append(("IMU rumbo (magnetómetro)", True,
              "se usa" if cal.get("mag", 0) >= 2 and ses.usar_heading else "no se usa (mag < 2): solo giroscopio",
              False))
    can = tel.get("can") or {}
    err = (can.get("txerr", 0) or 0) / max(can.get("tx", 1) or 1, 1)
    r.append(("CAN: errores de envío", err < 0.30, f"{100 * err:.0f} % (revisar terminaciones si > 30 %)", False))
    fl = ses.tasa("lidar", ahora)
    r.append(("LiDAR VLP-16 (vueltas)", fl >= 5, f"{fl:.1f} Hz (esperado ~10)", True))
    r.append(("LiDAR ve conos", ses.n_conos_lidar >= 4, f"{ses.n_conos_lidar} clusters tamaño cono", False))
    if ses.con_camara:
        fc = ses.tasa("camara", ahora)
        r.append(("Cámara ZED (emisor)", fc >= 5, f"{fc:.1f} Hz", False))
    fit = ses.m.last_lane_fit
    if fit is not None and fit.valid:
        txt = f"centro a {fit.center_offset:+.2f} m" + (f", ancho {fit.width:.1f} m" if fit.width else " (una orilla)")
    else:
        txt = "todavía no (el auto no arranca hasta ver el carril)"
    r.append(("Carril de conos detectado", bool(fit is not None and fit.valid), txt, False))
    return r


def imprimir_verificacion(res):
    print("\n" + "=" * 78)
    print(" VERIFICACIÓN PREVIA")
    print("=" * 78)
    for nombre, ok, det, crit in res:
        marca = "OK   " if ok else ("FALLA" if crit else "AVISO")
        print(f" [{marca}] {nombre:42s} {det}")
    print("=" * 78)
    return all(ok or not crit for _, ok, _, crit in res)


# =============================================================================
# Monitor (laptop) y teclado
# =============================================================================
class Monitor:
    def __init__(self, ip):
        self.ip = ip
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if ip else None
        self.t = 0.0

    def enviar(self, ses, st, ahora, extra):
        if self.sock is None or ahora - self.t < 1.0 / MONITOR_HZ:
            return
        self.t = ahora
        m = ses.m
        px, py, pp = pose_arranque(m)
        objs = []
        for o in m.objects.confirmed():
            x, y = a_arranque(m, o.x, o.y)
            objs.append([round(float(x), 2), round(float(y), 2), 1 if o.kind == CONE else 0])
        plan = []
        if m.plan is not None:
            ss = m.plan.s[::4]
            dd = m.plan.d[::4]
            xl, yl, _ = m.path.to_local(ss, dd)
            xa, ya = a_arranque(m, xl, yl)
            plan = [[round(float(a), 2), round(float(b), 2)] for a, b in zip(np.atleast_1d(xa), np.atleast_1d(ya))]
        c = st.cmd if st is not None else None
        msg = {"t": round(ahora, 2), "modo": ses.modo, "estado": st.state if st else "VERIFICANDO",
               "mpc": st.mpc_status if st else "", "v": round(float(m.ekf.x[V]), 2),
               "d": round(float(m.ekf.x[D]), 2), "epsi": round(float(m.ekf.x[EPSI]), 3),
               "delta": round(float(m.ekf.x[DELTA]), 3), "d_f": None if m.plan is None else round(float(m.plan.d_f), 2),
               "pose": [round(px, 2), round(py, 2), round(pp, 3)], "odometro": round(ses.odometro, 1),
               "cmd": None if c is None else [c.steer_pct, c.brake_pct, c.throttle_pct],
               "objetos": objs[:300], "plan": plan,
               "tasas": {k: round(ses.tasa(k, ahora), 1) for k in ses.tasas},
               "paso_ms": round(ses.pasos_ms[-1], 1) if ses.pasos_ms else None,
               "falla": getattr(ses.hw, "fault", None),
               "eventos": [str(e[1]) for e in m.events[-6:]], **extra}
        try:
            data = json.dumps(msg).encode()
            if len(data) > 60000:
                msg["objetos"] = objs[:80]
                data = json.dumps(msg).encode()
            self.sock.sendto(data, (self.ip, PUERTO_MONITOR))
        except OSError:
            pass


def hilo_teclado(cola_tecla, alto):
    while not alto.is_set():
        try:
            linea = sys.stdin.readline()
        except Exception:
            return
        if not linea:
            time.sleep(0.2)
            continue
        cola_tecla.put(linea.strip().lower())


def iniciar_emisor(args, salida):
    if getattr(args, "sin_camara", False) or getattr(args, "emisor_externo", False) or args.modo == "simulacion":
        return None
    emisor = AQUI / "jetson_vision_emisor.py"
    cmd = [sys.executable, str(emisor), "--destino", "127.0.0.1"]
    if args.monitor and "--miniatura" in emisor.read_text(encoding="utf-8", errors="ignore"):
        cmd += ["--miniatura", args.monitor]      # solo si el emisor ya tiene esa opción
    log = open(salida / "emisor.log", "w")
    print("Arrancando emisor de visión:", " ".join(cmd))
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)


# =============================================================================
# Fuentes de percepción (este programa: VLP-16 directo + emisor UDP, o simulación).
# nodo_autonomo67.py define otra fuente (tópicos ROS 2) y reutiliza todo lo demás.
# =============================================================================
class FuenteLocal:
    nombre = "local"

    def argumentos(self, ap):
        ap.add_argument("--sin-camara", action="store_true")
        ap.add_argument("--emisor-externo", action="store_true")
        ap.add_argument("--escenario", choices=["rebase", "recto"], default="rebase")

    def iniciar(self, args, P, hw, cola, teclas, t0, alto, salida):
        if args.modo == "simulacion":
            hilos = [threading.Thread(target=hilo_sim_percepcion, args=(cola, t0, alto, hw, not args.sin_camara),
                                      daemon=True)]
        else:
            hilos = [threading.Thread(target=psrc.hilo_velodyne, args=(cola, t0, alto, psrc.filtro_nube(P)),
                                      daemon=True)]
            if not args.sin_camara:
                hilos.append(threading.Thread(target=psrc.hilo_udp,
                                              args=(cola, t0, alto, PUERTO_CAMARA, "camara"), daemon=True))
        self.emisor = iniciar_emisor(args, salida)
        for h in hilos:
            h.start()

    def espera_verificacion(self, args):
        return VERIFICACION_S + (8.0 if self.emisor is not None else 0.0)    # la ZED tarda en abrir

    def listo(self, ses, ahora):
        return True

    def publicar(self, ses, st, ahora, extra):
        pass

    def detener(self):
        if self.emisor is not None:
            self.emisor.terminate()


# =============================================================================
# Programa
# =============================================================================
def construir(args):
    P = ps.construir_parametros()
    # construir_parametros() fija los mapas de actuadores con constantes de prueba_sombra.py;
    # aquí mandan los de rebe/config/vehicle.yaml (ahí está throttle_t0 = 45 medido en banco)
    from rebe.config import load_default_params
    P.mapping = load_default_params().mapping
    P.hardware.port = args.puerto
    P.hardware.deadline = DEADLINE_HW_S
    if args.v_crucero is not None:
        P.planner.v_cruise = args.v_crucero
    if args.modo == "sombra":
        P.ekf.sigma_a, P.ekf.sigma_delta_cmd = psrc.EKF_SIGMA_A_RC, psrc.EKF_SIGMA_DELTA_RC
    else:
        # construir_parametros() sube el ruido de proceso para cuando maneja un humano;
        # aquí el sistema conoce sus propios comandos: valores normales
        from rebe.config import load_default_params
        d = load_default_params().ekf
        P.ekf.sigma_a, P.ekf.sigma_delta_cmd = d.sigma_a, d.sigma_delta_cmd
    return P


def main(fuente=None, modos=("simulacion", "sombra", "real"), monitor_defecto=IP_MONITOR):
    fuente = fuente or FuenteLocal()
    ap = argparse.ArgumentParser(description="AMR TEC 1 — programa autónomo de un solo comando")
    ap.add_argument("--modo", choices=list(modos), required=True)
    ap.add_argument("--puerto", default=PUERTO_FEATHER)
    ap.add_argument("--monitor", default=monitor_defecto, help="IP de la laptop ('' = no mandar)")
    ap.add_argument("--duracion", type=float, default=600.0)
    ap.add_argument("--distancia", type=float, default=0.0, help="detenerse tras recorrer esto [m] (0 = sin límite)")
    ap.add_argument("--v-crucero", type=float, default=None)
    ap.add_argument("--sin-encoder", action="store_true",
                    help="ignorar el encoder: la velocidad sale de la odometría visual de la ZED")
    ap.add_argument("--sin-watchdog-acepto", action="store_true")
    ap.add_argument("--forzar", action="store_true", help="arrancar aunque haya FALLAS no de seguridad")
    ap.add_argument("--auto-arranque", action="store_true", help="(simulación/pruebas) no pedir ARRANCAR")
    fuente.argumentos(ap)
    args = ap.parse_args()

    modo = args.modo
    con_camara = not args.sin_camara
    P = construir(args)
    salida = Path(CARPETA_SALIDA) / f"{datetime.now():%Y%m%d_%H%M%S}_{modo}"
    salida.mkdir(parents=True, exist_ok=True)
    print(getattr(fuente, "cabecera", None) or __doc__.split("MODOS")[0])
    print(f" Modo: {modo.upper()}   cámara: {'sí' if con_camara else 'no'}   v_crucero: {P.planner.v_cruise} m/s"
          f"   salida: {salida}")

    # ---------------- hardware (en verificación SIEMPRE solo lectura)
    if modo == "simulacion":
        hw = MundoSimulado(P, args.escenario)
    else:
        hw = FeatherSoloLectura(P.hardware)
        try:
            hw.open()
        except Exception as e:
            sys.exit(f"No se pudo abrir el Feather en {args.puerto}: {e}")

    master = (MasterSombra if modo == "sombra" else MasterReal)(P, hw, require_lane_fit=True)
    if modo == "sombra":
        master.zupt_on_hold = False
    ses = Sesion(P, master, hw, salida, modo, con_camara)
    ses.usar_encoder = not args.sin_encoder
    master.heartbeat = ses.hb

    cola, alto, t0 = queue.Queue(), threading.Event(), time.monotonic()
    teclas = queue.Queue()
    fuente.iniciar(args, P, hw, cola, teclas, t0, alto, salida)
    threading.Thread(target=hilo_teclado, args=(teclas, alto), daemon=True).start()
    mon = Monitor(args.monitor or None)

    def procesar(hasta_t=None):
        while True:
            try:
                t, src, datos = cola.get_nowait()
            except queue.Empty:
                return
            if src == "error":
                print("ERROR:", datos)
            else:
                ses.evento(t, src, datos)

    # ---------------- 1) verificación previa (sin mover nada)
    espera = fuente.espera_verificacion(args)
    print(f"\nRecolectando datos para la verificación (hasta {espera:.0f} s) ...")
    t_fin = time.monotonic() + espera
    t_listo = None
    while time.monotonic() < t_fin:
        ahora = time.monotonic() - t0
        ses.leer_feather(ahora)
        procesar()
        mon.enviar(ses, None, ahora, {"verificacion": True})
        fuente.publicar(ses, None, ahora, {"verificacion": True})
        if fuente.listo(ses, ahora):                     # sensores llegando: VERIFICACION_S más y listo
            t_listo = t_listo or time.monotonic()
            if time.monotonic() - t_listo >= VERIFICACION_S:
                break
        time.sleep(0.02)
    res = verificar(ses, modo, args, time.monotonic() - t0)
    ok = imprimir_verificacion(res)
    seguridad = ("Radio vivo", "CH4 en SERIAL (-100)", "Hombre muerto (CH3 sostenido, CH5 enable)",
                 "Firmware sin watchdog (v3.1)", "Auto quieto", "Feather: telemetría")
    fallas_seg = [n for n, o, _, c in res if not o and c and n in seguridad]
    if not ok and (fallas_seg or not args.forzar):
        print("No se arranca. Corrige las FALLAS" + ("" if fallas_seg else " o usa --forzar") + ".")
        alto.set()
        fuente.detener()
        hw.close()
        ses.cerrar({"arranque": False, "verificacion": res})
        return

    # ---------------- 2) confirmación y arranque
    if modo == "real" and not args.auto_arranque:
        print("\n  EL AUTO SE VA A MOVER SOLO. Hombre muerto en la mano, acompañante en su lugar.")
        print("  Escribe ARRANCAR y Enter (otra cosa cancela): ", end="", flush=True)
        try:
            resp = teclas.get(timeout=120)
        except queue.Empty:
            resp = ""
        if resp != "arrancar":
            print("Cancelado.")
            alto.set()
            fuente.detener()
            hw.close()
            ses.cerrar({"arranque": False, "cancelado": True})
            return
        hw.close()                                         # cerrar solo lectura -> abrir el real
        link = LinkParams(log_path=str(salida / "enlace.jsonl"))
        hw = InterpreterSerial(P.hardware, link_params=link)
        hw.open()                                          # MODE SERIAL, TEL 50, espera telemetría
        hw.send(master.mapper.command(0.0, 0.0, 0.0, hold=True))   # freno de inmediato (v3.1 lo suelta)
        master.hw = hw
        ses.hw = hw
    print("\nCORRIENDO.  p+Enter = parar suave   r+Enter = rearmar   q+Enter / Ctrl+C = paro de emergencia\n")

    # ---------------- 3) lazo principal
    dt = 1.0 / P.rates.control
    t_sig = time.monotonic() - t0
    t_pant = 0.0
    st = None
    ultimo_cmd = None
    parando = None                                         # razón del paro suave final
    motivo_fin = "duracion"
    t_inicio = time.monotonic() - t0
    try:
        while True:
            ahora = time.monotonic() - t0
            if ahora - t_inicio > args.duracion and parando is None:
                parando = "duracion"
            ses.leer_feather(ahora)
            procesar()
            try:
                tecla = teclas.get_nowait()
            except queue.Empty:
                tecla = None
            if tecla == "p" and parando is None:
                parando = "operador"
            elif tecla == "r":
                master.rearm()
                if hasattr(hw, "clear_fault") and getattr(hw, "fault", None):
                    hw.clear_fault()
                print(">> rearmado")
            elif tecla == "q":
                motivo_fin = "salida_inmediata"
                break
            if args.distancia > 0 and ses.odometro >= args.distancia and parando is None:
                parando = "distancia"
            if ahora >= t_sig:
                t_sig += dt
                if t_sig < ahora:                          # nos atrasamos: no acumular
                    t_sig = ahora + dt
                if parando is None:
                    st = ses.paso(ahora)
                    ultimo_cmd = st.cmd
                else:                                      # paro suave: frenar hasta quieto
                    v = float(master.ekf.x[V])
                    master.ekf.predict_to(max(ahora, master.ekf.t))
                    cmd = master.mapper.command(float(master.ekf.x[DELTA]), P.vehicle.a_comfort, v, hold=v < 0.05)
                    hw.send(cmd)
                    ultimo_cmd = cmd
                    ses.odometro += max(v, 0.0) * dt
                    if abs(ses.v_enc) < 0.03 and v < 0.05:
                        if not hasattr(main, "_quieto"):
                            main._quieto = ahora
                        if ahora - main._quieto > 1.0:
                            motivo_fin = parando
                            break
                if getattr(hw, "fault", None) and modo == "real":
                    if not getattr(main, "_falla_avisada", False):
                        print(f"\n!! FALLA DEL ENLACE: {hw.fault}  (frenado; r+Enter para limpiar si ya es seguro)")
                        main._falla_avisada = True
                else:
                    main._falla_avisada = False
            mon.enviar(ses, st, ahora, {"parando": parando})
            fuente.publicar(ses, st, ahora, {"parando": parando})
            if ahora - t_pant >= 1.0 and st is not None:
                t_pant = ahora
                c = ultimo_cmd or st.cmd
                print(f"t={ahora - t_inicio:6.1f}s {st.state:6s} {st.mpc_status[:14]:14s} v={float(master.ekf.x[V]):.2f} "
                      f"d={st.x[1]:+.2f} d_f={'' if st.d_f is None else f'{st.d_f:+.2f}'} "
                      f"cmd dir {c.steer_pct:3d} fr {c.brake_pct:3d} acel {c.throttle_pct:3d} | "
                      f"odo {ses.odometro:5.1f} m | LiDAR {ses.tasa('lidar', ahora):4.1f} Hz "
                      f"cam {ses.tasa('camara', ahora):4.1f} Hz | paso {ses.pasos_ms[-1] if ses.pasos_ms else 0:4.0f} ms"
                      + (f" | PARANDO ({parando})" if parando else ""))
                nuevos = master.events[getattr(main, "_n_ev", 0):]
                main._n_ev = len(master.events)
                for e in nuevos:
                    print("   evento:", e[1], *[x for x in e[2:3] if not isinstance(x, np.ndarray)])
            time.sleep(0.003)
    except KeyboardInterrupt:
        motivo_fin = "ctrl_c"
        print("\nCtrl+C")
    finally:
        if motivo_fin in ("ctrl_c", "salida_inmediata"):
            hw.emergency_stop()
        alto.set()
        fuente.detener()
        time.sleep(0.2)
        hw.close()                                         # real: paro + MODE RADIO
        resumen = ses.cerrar({"motivo_fin": motivo_fin, "duracion_s": round(time.monotonic() - t0 - t_inicio, 1),
                              "falla_enlace": getattr(hw, "fault", None),
                              "tasas_finales": {k: round(ses.tasa(k, time.monotonic() - t0, 5.0), 1)
                                                for k in ses.tasas}})
        print("\nFIN:", motivo_fin)
        print(json.dumps(resumen, indent=1, default=str))
        print(f"Bitácoras en {salida}")


if __name__ == "__main__":
    main()