#!/usr/bin/env python3
"""
EMISOR DE VISIÓN — JETSON B (ZED 2i)
====================================
Corre en el JETSON B. Toma la cámara ZED 2i, detecta conos/obstáculos, obtiene su
posición 3D con la profundidad estéreo y la odometría visual (seguimiento posicional
de la ZED), y lo manda por UDP al JETSON A, donde corre el sistema
(prueba_sombra_rc.py / prueba_sombra.py --percepcion udp / el Master Controller).

CONEXIONES
    ZED 2i ---USB 3.0 (puerto azul, cable original)---> JETSON B
    JETSON B ---Ethernet---> SWITCH <---Ethernet--- JETSON A (y el LiDAR)
    Mensajes: UDP, JETSON B -> IP_JETSON_A:PUERTO_UDP, un datagrama JSON por cuadro.

FORMATO DEL MENSAJE (lo que espera el Jetson A)
    {"src": "jetson_b", "seq": 123,
     "latency": 0.045,                       # edad del cuadro al enviarlo [s]
     "camera": [{"bearing": rad, "label": "cone", "confidence": 0.9, "range": m}, ...],
     "vo": {"v": m/s, "w": rad/s}}           # solo si el seguimiento posicional está OK
    Marco de la CÁMARA: x adelante, y izquierda, z arriba (RIGHT_HANDED_Z_UP_X_FWD).
    La posición de la cámara respecto al eje trasero se aplica en el Jetson A (URDF o
    CAMARA_X/Y/YAW de prueba_sombra.py). No hace falta sincronizar relojes: el Jetson A
    resta "latency" a su hora de llegada.

PREPARACIÓN (una vez, en el Jetson B)
    1. ZED SDK para su versión de JetPack (stereolabs.com/developers) y la API de Python:
         python3 /usr/local/zed/get_python_api.py
    2. pip install numpy opencv-python   (OpenCV suele venir con JetPack)
    3. Copie este repositorio (rebe) al Jetson B: se usan rebe.perception.zed_*.
    4. IP fija en la misma subred que el Jetson A (ver prueba_sombra_rc.py) y:
         ping 192.168.1.10
    5. Detector: DETECTOR = "color" usa un umbral HSV para conos naranjas (punto de
       partida; ajuste HSV_* con conos reales y la luz del estacionamiento) o
       DETECTOR = "modelo" para su red entrenada (complete detectar_con_modelo()).

CÓMO CORRERLO
    python3 examples/jetson_vision_emisor.py --destino 192.168.1.10
    python3 examples/jetson_vision_emisor.py --destino 192.168.1.10 --ver      # ventana con detecciones
    python3 examples/jetson_vision_emisor.py --destino 192.168.1.10 --simulado # sin cámara: prueba de red
    En el Jetson A el tablero muestra "cámara  15.0 Hz" cuando los datos llegan.

Nota: escrito para la API de Python del ZED SDK 4.x. Si usa otra versión, revise los
nombres marcados con  # ZED-API.
"""
# =============================================================================
IP_JETSON_A = "192.168.1.10"
PUERTO_UDP = 5005
FRECUENCIA_ENVIO = 15.0          # [Hz]
RESOLUCION = "HD720"             # ZED-API: sl.RESOLUTION.<...>
FPS_CAMARA = 30
MODO_PROFUNDIDAD = "NEURAL"      # ZED-API: sl.DEPTH_MODE.<...>  (o "ULTRA")
PROFUNDIDAD_MAX = 20.0           # [m]
DETECTOR = "color"               # "color" | "modelo"
# Umbral HSV de OpenCV (H 0-179) para conos naranjas                       PENDIENTE
HSV_MIN = (5, 120, 100)
HSV_MAX = (25, 255, 255)
AREA_MIN_PX = 150                # cajas más pequeñas se ignoran
CONFIANZA_COLOR = 0.6
# =============================================================================
import argparse
import json
import math
import socket
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebe.perception import CONE, zed_objects_to_detections, zed_pose_to_odometry   # noqa: E402


# ----------------------------------------------------------------- detectores
def detectar_por_color(bgr):
    """Cajas (x1, y1, x2, y2, etiqueta, confianza) de manchas naranjas con forma de cono."""
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(HSV_MIN), np.array(HSV_MAX))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cajas = []
    for c in cnts:
        x, y, w, h = cv2.boundingRect(c)
        if w * h >= AREA_MIN_PX and h >= 0.7 * w:          # los conos son más altos que anchos
            cajas.append((x, y, x + w, y + h, CONE, CONFIANZA_COLOR))
    return cajas


def detectar_con_modelo(bgr):
    """
    PENDIENTE: su red (p. ej. YOLO entrenada con conos y personas/obstáculos).
    Debe regresar [(x1, y1, x2, y2, etiqueta, confianza)] en píxeles de la imagen IZQUIERDA,
    con etiqueta "cone" para conos y "obstacle" (o "person") para lo demás.
    """
    raise NotImplementedError("Complete detectar_con_modelo() con su detector.")


def posicion_3d(xyz, caja):
    """Mediana de los puntos 3D válidos en el centro de la caja (marco de la cámara)."""
    x1, y1, x2, y2 = caja[:4]
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
    hw, hh = max(2, (x2 - x1) // 4), max(2, (y2 - y1) // 4)
    p = xyz[max(cy - hh, 0):cy + hh, max(cx - hw, 0):cx + hw, :3].reshape(-1, 3)
    p = p[np.all(np.isfinite(p), axis=1)]
    return np.median(p, axis=0) if len(p) >= 3 else None


def yaw_de_cuaternion(q):
    ox, oy, oz, ow = q
    return math.atan2(2.0 * (ow * oz + ox * oy), 1.0 - 2.0 * (oy * oy + oz * oz))


# ----------------------------------------------------------------- cámara real
def correr_zed(destino, ver=False):
    import pyzed.sl as sl                                                   # ZED-API
    zed = sl.Camera()
    init = sl.InitParameters()
    init.camera_resolution = getattr(sl.RESOLUTION, RESOLUCION)             # ZED-API
    init.camera_fps = FPS_CAMARA
    init.depth_mode = getattr(sl.DEPTH_MODE, MODO_PROFUNDIDAD)              # ZED-API
    init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD   # ZED-API
    init.coordinate_units = sl.UNIT.METER
    init.depth_maximum_distance = PROFUNDIDAD_MAX
    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        sys.exit(f"No se pudo abrir la ZED 2i: {err}")
    zed.enable_positional_tracking(sl.PositionalTrackingParameters())       # odometría visual
    rt = sl.RuntimeParameters()
    img, nube, pose = sl.Mat(), sl.Mat(), sl.Pose()
    detectar = detectar_por_color if DETECTOR == "color" else detectar_con_modelo
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    pose_prev, seq, t_envio = None, 0, 0.0
    print(f"ZED 2i abierta. Enviando a {destino}:{PUERTO_UDP}  (Ctrl+C para salir)")
    try:
        while True:
            if zed.grab(rt) != sl.ERROR_CODE.SUCCESS:
                continue
            t_img = zed.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds() * 1e-9     # ZED-API
            zed.retrieve_image(img, sl.VIEW.LEFT)
            zed.retrieve_measure(nube, sl.MEASURE.XYZ)
            bgr = img.get_data()[:, :, :3]
            xyz = nube.get_data()
            cajas = detectar(bgr)
            pos, etq, conf = [], [], []
            for c in cajas:
                p = posicion_3d(xyz, c)
                if p is not None:
                    pos.append(p); etq.append(c[4]); conf.append(c[5])
            dets = zed_objects_to_detections(np.array(pos) if pos else np.zeros((0, 3)), etq, conf, t_img)
            vo = None
            if zed.get_position(pose, sl.REFERENCE_FRAME.WORLD) == sl.POSITIONAL_TRACKING_STATE.OK:
                tr = pose.get_translation(sl.Translation()).get()
                q = pose.get_orientation(sl.Orientation()).get()
                actual = (float(tr[0]), float(tr[1]), yaw_de_cuaternion(q), t_img)
                if pose_prev is not None:
                    r = zed_pose_to_odometry(pose_prev, actual)
                    if r is not None:
                        vo = {"v": round(r[0], 4), "w": round(r[1], 5)}
                pose_prev = actual
            ahora_cam = zed.get_timestamp(sl.TIME_REFERENCE.CURRENT).get_nanoseconds() * 1e-9
            if time.monotonic() - t_envio >= 1.0 / FRECUENCIA_ENVIO:
                t_envio = time.monotonic()
                enviar(sock, destino, seq, max(0.0, ahora_cam - t_img), dets, vo)
                seq += 1
            if ver:
                import cv2
                vis = bgr.copy()
                for c in cajas:
                    cv2.rectangle(vis, (c[0], c[1]), (c[2], c[3]), (0, 255, 0), 2)
                cv2.imshow("Jetson B - detecciones", vis)
                if cv2.waitKey(1) == 27:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        zed.disable_positional_tracking()
        zed.close()


def enviar(sock, destino, seq, edad, dets, vo):
    msg = {"src": "jetson_b", "seq": seq, "latency": round(edad, 4),
           "camera": [{"bearing": round(d.bearing, 5), "label": d.label,
                       "confidence": round(d.confidence, 3), "range": round(d.range, 3)} for d in dets]}
    if vo is not None:
        msg["vo"] = vo
    sock.sendto(json.dumps(msg).encode(), (destino, PUERTO_UDP))


# ----------------------------------------------------------------- sin cámara
def correr_simulado(destino, duracion=600.0):
    """Corredor de conos visto desde un vehículo que avanza a 1 m/s (prueba de red)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    xs = np.arange(0.0, 200.0, 3.0)
    conos = np.array([(x, 3.5) for x in xs] + [(x, -3.5) for x in xs])
    t0, seq = time.monotonic(), 0
    print(f"Modo simulado: enviando a {destino}:{PUERTO_UDP}")
    while time.monotonic() - t0 < duracion:
        x_veh = 1.0 * (time.monotonic() - t0)
        rel = conos - np.array([x_veh + 1.6, 0.0])                # visto desde la cámara
        pos = np.column_stack([rel, np.zeros(len(rel))])
        dets = zed_objects_to_detections(pos, [CONE] * len(pos), [0.8] * len(pos), 0.0)
        enviar(sock, destino, seq, 0.03, dets, {"v": 1.0, "w": 0.0})
        seq += 1
        time.sleep(1.0 / FRECUENCIA_ENVIO)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Emisor de visión del Jetson B (ZED 2i -> UDP)")
    ap.add_argument("--destino", default=IP_JETSON_A)
    ap.add_argument("--ver", action="store_true")
    ap.add_argument("--simulado", action="store_true")
    a = ap.parse_args()
    correr_simulado(a.destino) if a.simulado else correr_zed(a.destino, a.ver)
