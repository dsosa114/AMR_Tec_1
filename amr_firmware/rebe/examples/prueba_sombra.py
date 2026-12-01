#!/usr/bin/env python3
"""
PRUEBA EN MODO SOMBRA (shadow test) — AMR TEC 1
================================================
Una persona maneja el vehículo con el control RC, como siempre. Esta prueba
corre TODO el sistema autónomo (EKF, Frenet, percepción, planeación, MPC y
Master Controller) con los sensores reales, pero NUNCA envía comandos al
vehículo: solo registra lo que el sistema HABRÍA mandado, para compararlo
contra lo que hizo el conductor.

    python examples/prueba_sombra.py                      # prueba en vivo
    python examples/prueba_sombra.py --replay LOG/raw.jsonl   # repetir una prueba grabada
    python examples/prueba_sombra.py --percepcion virtual     # conos/obstáculos virtuales

Salida (carpeta CARPETA_SALIDA/<fecha_hora>/):
    raw.jsonl     datos crudos de sensores con tiempo (sirve para --replay)
    pasos.csv     estado estimado + comandos que el sistema habría enviado, a 10 Hz
    eventos.json  cambios de estado (CRUISE/EVADE/STOP/WAIT), maniobras
    resumen.json  métricas de la prueba
    sombra.png    gráficas

SEGURIDAD: este script no abre el puerto del Intérprete y no escribe en ningún
puerto. El vehículo se maneja SOLO con el RC; el operador mantiene el
hombre-muerto (CH3/CH5) como en cualquier prueba.
"""
# =============================================================================
# MEDIDAS DEL VEHÍCULO  (editar aquí — los marcados PENDIENTE son estimaciones)
# =============================================================================
DISTANCIA_ENTRE_EJES = 1.40      # L [m]  (URDF de AMR_Tec_1: 1.3999)
VOLADIZO_TRASERO = 0.315         # eje trasero -> defensa trasera [m]   (malla del chasis)
VOLADIZO_DELANTERO = 1.685       # eje trasero -> defensa delantera [m] (malla del chasis)
ANCHO_VEHICULO = 1.17            # sobre las ruedas delanteras [m] (carrocería 1.12; para colisiones)
ALTURA_AMR = 0.62                # altura de la carrocería sobre el piso [m] (documentación)
DELTA_MAX_IZQUIERDA = 0.45       # ángulo máx. de rueda a la izquierda [rad]  PENDIENTE
DELTA_MAX_DERECHA = 0.45         # ángulo máx. de rueda a la derecha [rad] (magnitud)  PENDIENTE
VEL_MAX_DIRECCION = 0.35         # velocidad máx. del servo de dirección [rad/s]  PENDIENTE
TAU_DIRECCION = 0.30             # constante de tiempo del servo [s]       PENDIENTE
RETARDO_ACTUACION = 0.15         # comando -> movimiento [s]               PENDIENTE
RADIO_RUEDA = 0.288              # [m] URDF (el firmware usa 0.28): verificar con prueba de distancia
PULSOS_POR_REV = 10200           # pulsos por vuelta del EJE DEL MOTOR (como lo cuenta el firmware)
RELACION_ENGRANES = 1.0          # vueltas del motor por vuelta de rueda   PENDIENTE
SIGNO_ENCODER = +1               # +1 si los pulsos aumentan al avanzar

# Posición de los sensores respecto al EJE TRASERO (x adelante, y izquierda, en metros)
# Cámara ZED 2i: del URDF (ZED_link) + 6 cm a la izquierda, porque el SDK de la ZED mide
# desde el lente IZQUIERDO (línea base de 12 cm) y el URDF pone el centro de la cámara.
CAMARA_X, CAMARA_Y, CAMARA_YAW = 1.647, 0.058, 0.0
CAMARA_ALTURA = 0.883            # sobre el piso [m] (URDF; informativo)
# LiDAR Velodyne VLP-16: montado sobre la electrónica (Jetsons/switch, que no están en el
# URDF), por eso NO se toma del URDF.
LIDAR_X, LIDAR_Y, LIDAR_YAW = 1.30, 0.0, 0.0        # [m, m, rad]  x aprox. (verificar)
LIDAR_SOBRE_AMR = 0.12           # centro óptico del VLP-16 por encima de la carrocería [m] (puede cambiar)
LIDAR_ALTURA = ALTURA_AMR + LIDAR_SOBRE_AMR          # sobre el piso [m] -> 0.74

# IMU BNO055 (verificar en la primera prueba: al girar a la IZQUIERDA, gz debe ser > 0
# y el yaw del BNO055 debe DISMINUIR, porque crece en sentido horario)
SIGNO_GYRO_Z = +1
SIGNO_YAW = -1
USAR_HEADING_IMU = True          # el modo NDOF usa magnetómetro: puede saltar cerca del motor

# Mapeo a porcentajes (solo para registrar lo que se HABRÍA enviado)   PENDIENTE
DIRECCION_CENTRO_PCT = 55.0      # % de dirección con las ruedas rectas (calibración del firmware)
ACEL_T0_PCT, ACEL_KT, ACEL_KTV = 25.0, 20.0, 10.0   # acel% = t0 + kt*a + ktv*v
FRENO_B0_PCT, FRENO_KB = 40.0, 20.0                 # freno% = b0 + kb*(a_coast - a)

# =============================================================================
# CONFIGURACIÓN DE LA PRUEBA
# =============================================================================
PUERTO_SENSORES = "/dev/ttyACM0" # RP2040 de sensores (JSON a 20 Hz)
BAUD_SENSORES = 115200
FUENTE_PERCEPCION = "ninguna"    # "ninguna" | "udp" | "virtual"
PUERTO_UDP_PERCEPCION = 5005     # para "udp": JSON {"camera":[...], "lidar":[...], "vo":{"v","w"},
                                 #  "latency": s}. Cámara ZED 2i: cada detección con "range"
                                 #  (rebe.perception.zed_objects_to_detections lo arma)
PERCEPCION_VIRTUAL_HZ = 10.0
VIRTUAL_CORRIGE_EKF = True       # los conos virtuales acotan la incertidumbre lateral como lo harían
                                 # conos reales (no mueven la estimación: se dibujan desde ella)
ANCHO_CORREDOR = 7.0             # distancia entre las dos líneas de conos [m]  PENDIENTE
ESCENARIO_VIRTUAL = "recto"      # "recto" | "esquina_izquierda" | "esquina_derecha" | "T"
X_MURO_VIRTUAL = 30.0            # [m] muro de conos de la esquina (desde el punto de arranque)
ANCHO_SALIDA_VIRTUAL = 6.0       # [m] ancho del corredor de salida de la esquina
CONOS_VIRTUALES_ESPACIADO = 3.0  # [m]
CONOS_VIRTUALES_HASTA = 80.0     # [m] adelante del punto de arranque
OBSTACULOS_VIRTUALES = [         # (x, y, radio) [m] en el marco del punto de arranque
    (20.0, 0.0, 0.4),
]
VEL_CRUCERO = 1.0                # [m/s] referencia del planeador
R_SAFE = 0.5                     # radio de seguridad para obstáculos [m]
R_SAFE_CONO = 0.3                # radio de seguridad para conos [m]
DURACION_MAX = 600.0             # [s]
CARPETA_SALIDA = "sombra_logs"

# =============================================================================
import argparse
import csv
import json
import math
import queue
import socket
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebe.config import load_default_params                                   # noqa: E402
from rebe.control import MasterController                                    # noqa: E402
from rebe.control.hardware import HardwareInterface                          # noqa: E402
from rebe.frenet import DELTA, Extrinsics, vehicle_local_pose, wrap_angle                     # noqa: E402
from rebe.perception import (CONE, OBSTACLE, CameraDetection, ConeFusion,     # noqa: E402
                             FusionParams, LidarCluster)


def construir_parametros():
    P = load_default_params()
    v = P.vehicle
    v.wheelbase, v.l_rear, v.l_front, v.width = (DISTANCIA_ENTRE_EJES, VOLADIZO_TRASERO,
                                                 VOLADIZO_DELANTERO, ANCHO_VEHICULO)
    v.height = ALTURA_AMR
    v.delta_max, v.delta_min = DELTA_MAX_IZQUIERDA, -DELTA_MAX_DERECHA
    v.delta_rate_max, v.tau_delta, v.actuation_delay = VEL_MAX_DIRECCION, TAU_DIRECCION, RETARDO_ACTUACION
    P.encoder.ppr, P.encoder.wheel_radius, P.encoder.gear_ratio = PULSOS_POR_REV, RADIO_RUEDA, RELACION_ENGRANES
    m = P.mapping
    m.steer_c0 = DIRECCION_CENTRO_PCT
    m.steer_k_left = -DIRECCION_CENTRO_PCT / DELTA_MAX_IZQUIERDA          # 0 % = izquierda total
    m.steer_k_right = -(100.0 - DIRECCION_CENTRO_PCT) / DELTA_MAX_DERECHA  # 100 % = derecha total
    m.throttle_t0, m.throttle_kt, m.throttle_ktv = ACEL_T0_PCT, ACEL_KT, ACEL_KTV
    m.brake_b0, m.brake_kb = FRENO_B0_PCT, FRENO_KB
    P.planner.v_cruise, P.planner.r_safe, P.planner.r_safe_cone = VEL_CRUCERO, R_SAFE, R_SAFE_CONO
    # El conductor humano decide los comandos: el EKF no los conoce -> más ruido de proceso
    P.ekf.sigma_a = 1.0
    P.ekf.sigma_delta_cmd = 0.15
    return P


# =============================================================================
# Interfaz de hardware en sombra: NO envía nada, solo guarda lo que habría enviado
# =============================================================================
class InterfazSombra(HardwareInterface):
    def __init__(self):
        self.ultimo = None
        self.enviados = 0

    def open(self):
        pass

    def send(self, cmd):
        self.ultimo = cmd
        self.enviados += 1          # contados, NUNCA transmitidos

    def emergency_stop(self):
        pass

    def close(self):
        pass


class MasterSombra(MasterController):
    """Igual que el Master, pero el EKF no usa los comandos del sistema (el humano maneja)."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        # el humano maneja: los comandos del sistema no se aplican, así que el detector de
        # paro físico (que juzga esos comandos) no tiene sentido aquí
        self.estop.p.enabled = False
        self._marco = (0.0, 0.0, 0.0)      # origen del marco de maniobra en el marco de arranque
        reset_original = self.ekf.reset_frame

        def reset_con_registro(s0=None, d0=0.0, new_path=None):
            s0v = float(self.ekf.x[0]) if s0 is None else float(s0)
            xo, yo, po = self.path.to_local(s0v, d0)
            X, Y, P_ = self._marco
            c, s = math.cos(P_), math.sin(P_)
            self._marco = (X + c * float(xo) - s * float(yo), Y + s * float(xo) + c * float(yo),
                           P_ + float(po))
            return reset_original(s0, d0, new_path)
        self.ekf.reset_frame = reset_con_registro

    def pose_arranque(self):
        """Pose estimada (eje trasero) en el marco del punto de arranque, también tras vueltas."""
        xl, yl, pl = vehicle_local_pose(self.ekf.x, self.path)
        X, Y, P_ = self._marco
        c, s = math.cos(P_), math.sin(P_)
        return X + c * xl - s * yl, Y + s * xl + c * yl, P_ + pl

    def _finish(self, t, cmd, u, status, ms, info):
        st = super()._finish(t, cmd, u, status, ms, info)
        # entrada desconocida: dirección = la estimada (caminata aleatoria), aceleración 0
        self.ekf.set_command(np.array([self.ekf.x[DELTA], 0.0]))
        return st


# =============================================================================
# Fuentes de percepción
# =============================================================================
class PercepcionVirtual:
    """
    Conos (dos líneas) y obstáculos virtuales en el marco del punto de arranque, vistos
    desde la pose ESTIMADA por el EKF: percepción perfecta relativa a la estimación, para
    ejercitar planeación/MPC/seguridad mientras el humano maneja.
    """

    def __init__(self, fov_rango=15.0, fov_ang=0.61):
        from rebe.sim import l_corner, t_junction
        e, s_, W = ESCENARIO_VIRTUAL, CONOS_VIRTUALES_ESPACIADO, ANCHO_CORREDOR
        if e in ("esquina_izquierda", "esquina_derecha"):
            conos = l_corner(1 if e == "esquina_izquierda" else -1, W, ANCHO_SALIDA_VIRTUAL,
                             X_MURO_VIRTUAL, s_, -5.0)
            conos = [(o.x, o.y) for o in conos]
        elif e == "T":
            conos = [(o.x, o.y) for o in t_junction(W, ANCHO_SALIDA_VIRTUAL, X_MURO_VIRTUAL, s_, -5.0)]
        else:
            xs = np.arange(-5.0, CONOS_VIRTUALES_HASTA + 1e-9, s_)
            conos = [(x, 0.5 * W) for x in xs] + [(x, -0.5 * W) for x in xs]
        self.objetos = ([(x, y, 0.15, CONE) for x, y in conos]
                        + [(x, y, r, OBSTACLE) for x, y, r in OBSTACULOS_VIRTUALES])
        self.fov_rango, self.fov_ang = fov_rango, fov_ang
        self.cam = Extrinsics(CAMARA_X, CAMARA_Y, CAMARA_YAW)
        self.lid = Extrinsics(LIDAR_X, LIDAR_Y, LIDAR_YAW)

    @staticmethod
    def _a_sensor(ext, xb, yb):
        dx, dy = xb - ext.x, yb - ext.y
        c, s = math.cos(ext.yaw), math.sin(ext.yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def generar(self, pose, t):
        px, py, ppsi = pose
        cam, lid = [], []
        c, s = math.cos(ppsi), math.sin(ppsi)
        for (ox, oy, r, tipo) in self.objetos:
            dx, dy = ox - px, oy - py
            xb, yb = c * dx + s * dy, -s * dx + c * dy
            if xb < 0.3 or math.hypot(xb, yb) > self.fov_rango or abs(math.atan2(yb, xb)) > self.fov_ang:
                continue
            lx, ly = self._a_sensor(self.lid, xb, yb)
            lid.append(LidarCluster(lx, ly, 0.25 if tipo == CONE else 2 * r, 6, t))
            cx, cy = self._a_sensor(self.cam, xb, yb)
            # ZED 2i: la detección trae profundidad estéreo
            cam.append(CameraDetection(math.atan2(cy, cx), tipo, 0.85, math.hypot(cx, cy), t))
        return cam, lid


def percepcion_desde_json(d, t):
    """Formato UDP / raw: {"camera":[{"bearing","label","confidence","range"}],
                            "lidar":[{"x","y","extent","n"}]}  (marcos de cada sensor)."""
    cam = [CameraDetection(float(c["bearing"]), c.get("label", CONE), float(c.get("confidence", 0.8)),
                           c.get("range"), t) for c in d.get("camera", [])]
    lid = [LidarCluster(float(l["x"]), float(l["y"]), float(l.get("extent", 0.2)),
                        int(l.get("n", 3)), t) for l in d.get("lidar", [])]
    return cam, lid


# =============================================================================
# Sesión: alimenta al Master con eventos ordenados en el tiempo (vivo o replay)
# =============================================================================
class SesionSombra:
    def __init__(self, P, fuente: str, salida: Path, grabar_raw: bool, master_cls=None):
        self.P = P
        self.fuente = fuente
        self.hw = InterfazSombra()
        fusion = ConeFusion(FusionParams(), Extrinsics(CAMARA_X, CAMARA_Y, CAMARA_YAW),
                            Extrinsics(LIDAR_X, LIDAR_Y, LIDAR_YAW))
        # sin percepción real no hay ajuste de carril: la línea de referencia es la pose inicial
        self.master = (master_cls or MasterSombra)(P, self.hw, fusion=fusion,
                                                   require_lane_fit=(fuente == "udp"))
        self.master.zupt_on_hold = False
        self.master.lane_est.p.nominal_width = ANCHO_CORREDOR
        self.master.lane_model.p.nominal_width = ANCHO_CORREDOR
        self.master.lane_model.width = ANCHO_CORREDOR
        self.virtual = PercepcionVirtual() if fuente == "virtual" else None
        self.salida = salida
        salida.mkdir(parents=True, exist_ok=True)
        self.raw = open(salida / "raw.jsonl", "w") if grabar_raw else None
        self.csv_f = open(salida / "pasos.csv", "w", newline="")
        self.csv = csv.writer(self.csv_f)
        self.csv.writerow(["t", "estado", "s", "d", "e_psi", "v", "delta", "b_w", "std_d", "std_epsi",
                           "std_v", "delta_cmd", "a_cmd", "dir_pct", "freno_pct", "acel_pct", "zona",
                           "d_f", "mpc_estado", "mpc_ms", "fallback", "emergencia",
                           "x_est", "y_est", "v_encoder", "w_gyro"])
        self.dt_ctrl = 1.0 / P.rates.control
        self.t_sig_ctrl = None
        self.t_sig_virtual = None
        self._enc_prev = None       # (pulsos, timestamp_ms)
        self._v_enc = 0.0
        self._w = 0.0
        self._t_quieto = None
        self.n_sensores = 0
        self.n_percepcion = 0

    # ------------------------------------------------------------ eventos
    def evento(self, t, fuente, datos):
        if self.raw is not None:
            self.raw.write(json.dumps({"t": round(t, 4), "src": fuente, "data": datos}) + "\n")
        self.ticks_hasta(t)
        if fuente == "sensores":
            self._sensores(t, datos)
        elif fuente == "percepcion":
            lat = float(datos.get("latency", 0.0))
            cam, lid = percepcion_desde_json(datos, t - lat)
            self.master.on_perception(cam, lid, max(t - lat, self.master.ekf.t))
            self.n_percepcion += 1
            if "vo" in datos:            # odometría visual de la ZED 2i: {"v": m/s, "w": rad/s}
                self.master.on_visual_odometry(float(datos["vo"]["v"]), float(datos["vo"]["w"]),
                                               max(t - lat, self.master.ekf.t))

    def _sensores(self, t, d):
        if "pulsos" not in d:
            return                                    # líneas de estado del firmware
        self.n_sensores += 1
        m = self.master
        # velocidad desde pulsos (el encoder está en el eje del motor)
        p, ts = float(d["pulsos"]), float(d.get("timestamp", t * 1000.0))
        dt_fw = None
        if self._enc_prev is not None:
            dt_fw = (ts - self._enc_prev[1]) / 1000.0
            if dt_fw > 0:
                self._v_enc = (SIGNO_ENCODER * (p - self._enc_prev[0]) * 2 * math.pi * RADIO_RUEDA
                               / (PULSOS_POR_REV * RELACION_ENGRANES) / dt_fw)
                m.on_encoder(self._v_enc, t)
        self._enc_prev = (p, ts)
        # giroscopio (°/s -> rad/s) y heading (grados horario -> rad antihorario)
        self._w = SIGNO_GYRO_Z * math.radians(float(d["gz"]))
        m.on_gyro(self._w, t)
        if USAR_HEADING_IMU:
            m.on_imu_heading(float(wrap_angle(SIGNO_YAW * math.radians(float(d["yaw"])))), t)
        # ZUPT solo cuando el ENCODER dice que el vehículo está detenido
        if abs(self._v_enc) < 0.01:
            self._t_quieto = t if self._t_quieto is None else self._t_quieto
            if t - self._t_quieto > 0.5:
                m.on_measurement("zupt", 0.0, t)
        else:
            self._t_quieto = None

    def ticks_hasta(self, t):
        if self.t_sig_ctrl is None:
            self.t_sig_ctrl = t
            self.t_sig_virtual = t
        while self.virtual is not None and self.t_sig_virtual <= t:
            cam, lid = self.virtual.generar(self.master.pose_arranque(), self.t_sig_virtual)
            # Los conos virtuales se dibujan desde la pose estimada: su medición de carril
            # tiene innovación ~0 (no mueve la media) y solo acota P_dd, como conos reales.
            self.master.on_perception(cam, lid, max(self.t_sig_virtual, self.master.ekf.t),
                                      ekf_update=VIRTUAL_CORRIGE_EKF)
            self.n_percepcion += 1
            self.t_sig_virtual += 1.0 / PERCEPCION_VIRTUAL_HZ
        while self.t_sig_ctrl <= t:
            self._paso(self.t_sig_ctrl)
            self.t_sig_ctrl += self.dt_ctrl

    def _paso(self, t):
        st = self.master.step(max(t, self.master.ekf.t))
        c = st.cmd
        x, sd = st.x, st.std
        self.csv.writerow([f"{st.t:.3f}", st.state, *(f"{v:.4f}" for v in x),
                           f"{sd[1]:.4f}", f"{sd[2]:.4f}", f"{sd[3]:.4f}",
                           f"{st.u[0]:.4f}", f"{st.u[1]:.4f}",
                           c.steer_pct, c.brake_pct, c.throttle_pct, c.zone,
                           "" if st.d_f is None else f"{st.d_f:.3f}", st.mpc_status, f"{st.mpc_ms:.2f}",
                           st.info.get("mpc_fallback", ""), int(st.emergency),
                           *(f"{v:.3f}" for v in self.master.pose_arranque()[:2]),
                           f"{self._v_enc:.4f}", f"{self._w:.4f}"])

    def cerrar(self):
        if self.raw is not None:
            self.raw.close()
        self.csv_f.close()
        eventos = [list(map(lambda v: v.tolist() if isinstance(v, np.ndarray) else v, e))
                   for e in self.master.events]
        (self.salida / "eventos.json").write_text(json.dumps(eventos, indent=1, default=str))


# =============================================================================
# Fuentes en vivo (hilos que ponen eventos en una cola con el tiempo de llegada)
# =============================================================================
def hilo_serial(cola, t0, alto):
    import serial
    try:
        ser = serial.Serial(PUERTO_SENSORES, BAUD_SENSORES, timeout=0.1)
    except Exception as e:
        cola.put((time.monotonic() - t0, "error", f"No se pudo abrir {PUERTO_SENSORES}: {e}"))
        return
    while not alto.is_set():
        linea = ser.readline()
        if not linea:
            continue
        try:
            cola.put((time.monotonic() - t0, "sensores", json.loads(linea.decode("ascii", "ignore"))))
        except (ValueError, UnicodeDecodeError):
            pass
    ser.close()


def hilo_udp(cola, t0, alto):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", PUERTO_UDP_PERCEPCION))
    s.settimeout(0.2)
    while not alto.is_set():
        try:
            msg, _ = s.recvfrom(65535)
            cola.put((time.monotonic() - t0, "percepcion", json.loads(msg.decode())))
        except socket.timeout:
            continue
        except ValueError:
            pass
    s.close()


def correr_en_vivo(P, fuente, salida, duracion):
    print("=" * 70)
    print(" MODO SOMBRA — el sistema NO envía comandos. Maneje con el RC.")
    print(f" Sensores: {PUERTO_SENSORES}   Percepción: {fuente}   Salida: {salida}")
    print(" Ctrl+C para terminar.")
    print("=" * 70)
    ses = SesionSombra(P, fuente, salida, grabar_raw=True)
    cola, alto, t0 = queue.Queue(), threading.Event(), time.monotonic()
    hilos = [threading.Thread(target=hilo_serial, args=(cola, t0, alto), daemon=True)]
    if fuente == "udp":
        hilos.append(threading.Thread(target=hilo_udp, args=(cola, t0, alto), daemon=True))
    for h in hilos:
        h.start()
    ultimo_aviso = 0.0
    try:
        while time.monotonic() - t0 < duracion:
            try:
                t, src, datos = cola.get(timeout=0.05)
                if src == "error":
                    print("ERROR:", datos)
                    break
                ses.evento(t, src, datos)
            except queue.Empty:
                pass
            ahora = time.monotonic() - t0
            if ses.n_sensores == 0 and ahora > 3.0:
                print(f"AVISO: sin datos de {PUERTO_SENSORES} después de 3 s")
                ses.n_sensores = -1
            if ses.n_sensores > 0:
                ses.ticks_hasta(min(ahora, ses.master.ekf.t + 0.2))
            if ahora - ultimo_aviso > 2.0 and ses.master.log:
                st = ses.master.log[-1]
                print(f"t={st.t:6.1f}s  {st.state:6s} v={st.x[3]:.2f}m/s d={st.x[1]:+.2f}m "
                      f"delta={st.x[4]:+.3f}  ->  delta_cmd={st.u[0]:+.3f} a_cmd={st.u[1]:+.2f} "
                      f"(dir {st.cmd.steer_pct}% fr {st.cmd.brake_pct}% acel {st.cmd.throttle_pct}%) "
                      f"MPC {st.mpc_ms:.1f} ms")
                ultimo_aviso = ahora
    except KeyboardInterrupt:
        print("\nDetenido por el usuario.")
    finally:
        alto.set()
        ses.cerrar()
    return ses


def correr_replay(P, archivo, fuente, salida):
    ses = SesionSombra(P, fuente, salida, grabar_raw=False)
    with open(archivo) as f:
        for linea in f:
            e = json.loads(linea)
            if fuente != "udp" and e["src"] == "percepcion":
                continue
            ses.evento(float(e["t"]), e["src"], e["data"])
    ses.cerrar()
    return ses


# =============================================================================
# Resumen y gráficas
# =============================================================================
def reporte(ses: SesionSombra):
    m, P = ses.master, ses.P
    log = [s for s in m.log if s.mpc_status not in ("not_aligned",)]
    res = {"pasos": len(m.log), "comandos_transmitidos": 0, "comandos_calculados": ses.hw.enviados,
           "lecturas_sensores": ses.n_sensores, "cuadros_percepcion": ses.n_percepcion,
           "ekf": {k: dict(v) for k, v in m.ekf.stats.items()}}
    if log:
        ms = np.array([s.mpc_ms for s in log if s.mpc_ms > 0])
        conduciendo = [s for s in log if s.x[3] > 0.2 and s.mpc_ms > 0]
        estados = [s.state for s in log]
        res["tiempo_por_estado_s"] = {e: round(estados.count(e) / P.rates.control, 1) for e in set(estados)}
        if ms.size:
            res["mpc_ms"] = {"media": round(float(ms.mean()), 2), "p95": round(float(np.percentile(ms, 95)), 2),
                             "max": round(float(ms.max()), 2)}
        res["mpc_fallbacks"] = sum(1 for s in log if s.info.get("mpc_fallback", 0) not in (0, ""))
        if conduciendo:
            dh = np.array([s.x[4] for s in conduciendo]); dc = np.array([s.u[0] for s in conduciendo])
            res["direccion_sistema_vs_humano"] = {
                "rms_diferencia_rad": round(float(np.sqrt(np.mean((dc - dh) ** 2))), 4),
                "correlacion": round(float(np.corrcoef(dc, dh)[0, 1]), 3) if dh.std() > 1e-6 and dc.std() > 1e-6 else None,
                "muestras": len(conduciendo)}
        res["emergencias_que_habria_activado"] = sum(1 for s in log if s.emergency)
        res["tiempo_fuera_de_trayectoria_s"] = round(
            sum(1 for s in log if s.mpc_status == "tracking_lost") / P.rates.control, 1)
    (ses.salida / "resumen.json").write_text(json.dumps(res, indent=2))
    print(json.dumps(res, indent=2))
    try:
        graficas(ses)
    except Exception as e:      # matplotlib es opcional
        print("Sin gráficas:", e)


def graficas(ses: SesionSombra):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    with open(ses.salida / "pasos.csv") as f:
        filas = list(csv.DictReader(f))

    class _DF(dict):
        __getattr__ = dict.__getitem__

    def _col(k):
        try:
            return np.array([float(r[k]) if r[k] != "" else np.nan for r in filas])
        except ValueError:
            return np.array([r[k] for r in filas])
    df = _DF({k: _col(k) for k in filas[0]})
    col = {"CRUISE": "#2a6fdb", "EVADE": "#e08a00", "STOP": "#c0392b", "WAIT": "#7f8c8d", "TURN": "#16a085"}
    fig, ax = plt.subplots(2, 3, figsize=(17, 8.5))
    a = ax[0, 0]
    for e, c in col.items():
        k = df.estado == e
        if k.any():
            a.scatter(df.x_est[k], df.y_est[k], s=4, color=c, label=e)
    if ses.virtual is not None:
        for (ox, oy, r, tipo) in ses.virtual.objetos:
            if tipo == CONE:
                a.plot(ox, oy, "^", color="#f39c12", ms=4)
            else:
                a.add_patch(plt.Circle((ox, oy), r, color="k", alpha=0.6))
    a.set_title("Trayectoria estimada (marco de arranque)")
    a.legend(fontsize=8); a.set_xlabel("x [m]"); a.set_ylabel("y [m]")
    a = ax[0, 1]
    a.plot(df.t, df.delta, label="δ conductor (estimada)")
    a.plot(df.t, df.delta_cmd, label="δ que mandaría el sistema")
    a.set_title("Dirección [rad]"); a.legend(fontsize=8); a.grid(alpha=.3)
    a = ax[0, 2]
    a.plot(df.t, df.v_encoder, alpha=.4, label="v encoder")
    a.plot(df.t, df.v, label="v EKF")
    a.plot(df.t, df.a_cmd, label="a que mandaría [m/s²]")
    a.set_title("Velocidad / aceleración"); a.legend(fontsize=8); a.grid(alpha=.3)
    a = ax[1, 0]
    a.plot(df.t, df.d, label="d EKF")
    a.fill_between(df.t, df.d - 2 * df.std_d, df.d + 2 * df.std_d, alpha=.25, label="±2σ")
    a.plot(df.t, df.d_f, "--", label="d_f plan")
    a.set_title("Desplazamiento lateral d [m]"); a.legend(fontsize=8); a.grid(alpha=.3)
    a = ax[1, 1]
    a.plot(df.t, df.dir_pct, label="dirección %"); a.plot(df.t, df.acel_pct, label="acelerador %")
    a.plot(df.t, df.freno_pct, label="freno %")
    a.set_title("Porcentajes que se HABRÍAN enviado"); a.legend(fontsize=8); a.grid(alpha=.3)
    a = ax[1, 2]
    a.plot(df.t, df.mpc_ms, ".", ms=2); a.axhline(1000 * ses.P.mpc.time_budget, color="r", ls="--")
    a.set_title("Tiempo de solución MPC [ms]"); a.grid(alpha=.3)
    for a in ax.flat[1:]:
        a.set_xlabel("t [s]")
    fig.tight_layout()
    fig.savefig(ses.salida / "sombra.png", dpi=110)
    print("Gráficas:", ses.salida / "sombra.png")


def main():
    ap = argparse.ArgumentParser(description="Prueba en modo sombra (no envía comandos)")
    ap.add_argument("--replay", help="raw.jsonl de una prueba anterior")
    ap.add_argument("--percepcion", choices=["ninguna", "udp", "virtual"], default=FUENTE_PERCEPCION)
    ap.add_argument("--duracion", type=float, default=DURACION_MAX)
    ap.add_argument("--salida", default=None)
    args = ap.parse_args()
    P = construir_parametros()
    salida = Path(args.salida or Path(CARPETA_SALIDA) / datetime.now().strftime("%Y%m%d_%H%M%S"))
    if args.replay:
        ses = correr_replay(P, args.replay, args.percepcion, salida)
    else:
        ses = correr_en_vivo(P, args.percepcion, salida, args.duracion)
    reporte(ses)


if __name__ == "__main__":
    main()
