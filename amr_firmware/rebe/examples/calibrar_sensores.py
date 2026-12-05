#!/usr/bin/env python3
"""
CALIBRACIÓN DE LA POSICIÓN DEL LiDAR Y DE LA CÁMARA (extrínsecos 2D) — JETSON A
===============================================================================
Calcula, para cada sensor, su posición en el marco del auto (eje TRASERO, x adelante,
y izquierda):  X [m], Y [m], YAW [rad].  Son los valores que usa la fusión
(rebe/perception/fusion.py) para emparejar los conos de la cámara con los del LiDAR;
con más de ~3° de error en el yaw los conos ya no se emparejan.

PREPARACIÓN EN EL PISO
    1. Auto detenido, en un lugar plano y despejado (nada más alrededor que los conos).
    2. Marca en el piso el centro del EJE TRASERO y la dirección "adelante" del auto
       (por ejemplo con un hilo tenso entre el centro de las dos llantas traseras y
       otro hacia el frente siguiendo el centro del auto).
    3. Coloca 4 o 5 conos en posiciones medidas con cinta, SIN que se tapen entre sí
       ni queden alineados en una sola fila. Posiciones por defecto (x adelante, y izquierda):
           ( 5, 0)  ( 8, +3)  ( 8, -3)  (12, +4)  (12, -4)       [m]
       Si los pones en otro lugar, pásalos con --conos "x,y;x,y;...".
    4. Mide al centro de la BASE de cada cono.

QUÉ DEBE ESTAR CORRIENDO
    - LiDAR VLP-16 conectado (UDP 2368 llega al Jetson).
    - Emisor de visión en el MISMO Jetson, mandando a localhost:
          python3 examples/jetson_vision_emisor.py --destino 127.0.0.1
      (si solo quieres calibrar el LiDAR, usa --solo lidar y no hace falta).

USO
    python3 examples/calibrar_sensores.py                       # captura 10 s y calcula
    python3 examples/calibrar_sensores.py --duracion 15
    python3 examples/calibrar_sensores.py --solo lidar
    python3 examples/calibrar_sensores.py --conos "5,0;8,3;8,-3;12,4;12,-4"
    python3 examples/calibrar_sensores.py --desde calib_20261204_120000.json  # recalcular sin capturar
    python3 examples/calibrar_sensores.py --prueba                # autoprueba con datos sintéticos

SALIDA
    - En pantalla: X, Y, YAW de cada sensor, el error de cada cono y las líneas para
      pegar en examples/prueba_sombra.py (CAMARA_X/Y/YAW y LIDAR_X/Y/YAW).
    - calib_<fecha>.json: la captura cruda (para recalcular con --desde) y el resultado.

CRITERIO DE ACEPTACIÓN
    Error medio por cono < 0.10 m y máximo < 0.20 m. Si un cono sale con mucho error,
    revisa su medición con cinta o que no lo tape otro objeto, y recalcula con --desde.
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebe.config import load_default_params                     # noqa: E402
from rebe.frenet import Extrinsics                                # noqa: E402
from rebe.perception.velodyne import CloudFilter, Vlp16Assembler  # noqa: E402

# ── Valores actuales (los mismos de examples/prueba_sombra.py) = punto de partida ──
CAMARA_X, CAMARA_Y, CAMARA_YAW = 1.647, 0.058, 0.0
LIDAR_X, LIDAR_Y, LIDAR_YAW = 1.30, 0.0, 0.0
LIDAR_ALTURA = 0.74               # centro óptico del VLP-16 sobre el piso [m]

CONOS_DEFAULT = "5,0;8,3;8,-3;12,4;12,-4"
PUERTO_LIDAR = 2368
PUERTO_VISION = 5005

CONO_EXTENSION = (0.05, 0.60)     # tamaño aceptado de un cluster de LiDAR como cono [m]
RADIO_AGRUPAR = 0.35              # detecciones de distintos cuadros a menos de esto = mismo objeto [m]
FRACCION_MIN = 0.4                # un objeto debe verse en al menos este % de los cuadros
COMPUERTA = 1.5                   # distancia máxima detección <-> cono medido al emparejar [m]


# =============================================================================
# Captura
# =============================================================================
def capturar(duracion: float, usar_lidar: bool, usar_camara: bool, P) -> dict:
    """Devuelve {"lidar": [[(x,y),...] por cuadro], "camara": [...]} en el marco de CADA sensor."""
    cap = {"lidar": [], "camara": []}
    socks = []
    if usar_lidar:
        sl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sl.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sl.bind(("0.0.0.0", PUERTO_LIDAR))
        sl.setblocking(False)
        socks.append(("lidar", sl))
        asm = Vlp16Assembler()
        filtro = CloudFilter(lidar_height=LIDAR_ALTURA)
        extr_l = Extrinsics(LIDAR_X, LIDAR_Y, LIDAR_YAW)   # solo para quitar la carrocería propia
    if usar_camara:
        sc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sc.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sc.bind(("0.0.0.0", PUERTO_VISION))
        sc.setblocking(False)
        socks.append(("camara", sc))

    print(f"Capturando {duracion:.0f} s ... no te muevas cerca de los conos.")
    t_fin = time.monotonic() + duracion
    ultimo_aviso = time.monotonic()
    while time.monotonic() < t_fin:
        hubo = False
        for nombre, s in socks:
            try:
                data, _ = s.recvfrom(65535)
            except BlockingIOError:
                continue
            hubo = True
            if nombre == "lidar":
                nube = asm.add(data)
                if nube is not None:
                    cls = filtro.clusters(nube, extr_l, P.vehicle)
                    lo, hi = CONO_EXTENSION
                    cap["lidar"].append([(c.x, c.y) for c in cls if lo <= c.extent <= hi])
            else:
                try:
                    msg = json.loads(data.decode("utf-8", "ignore"))
                except json.JSONDecodeError:
                    continue
                pts = []
                for d in msg.get("camera", []):
                    r = d.get("range")
                    if r is None or d.get("label", "cone") != "cone":
                        continue
                    b = float(d["bearing"])
                    pts.append((r * math.cos(b), r * math.sin(b)))
                cap["camara"].append(pts)
        if not hubo:
            time.sleep(0.002)
        if time.monotonic() - ultimo_aviso > 2.0:
            ultimo_aviso = time.monotonic()
            print(f"  cuadros LiDAR: {len(cap['lidar'])}   cuadros cámara: {len(cap['camara'])}")
    for _, s in socks:
        s.close()
    if usar_lidar and not cap["lidar"]:
        print("AVISO: no llegó ninguna vuelta del LiDAR (¿cable, IP 192.168.1.x, puerto 2368?)")
    if usar_camara and not cap["camara"]:
        print("AVISO: no llegó nada de la cámara (¿corre jetson_vision_emisor.py --destino 127.0.0.1?)")
    return cap


# =============================================================================
# Cálculo
# =============================================================================
def objetos_estables(cuadros: list) -> np.ndarray:
    """Agrupa las detecciones de todos los cuadros y devuelve el promedio de las que se repiten."""
    if not cuadros:
        return np.zeros((0, 2))
    grupos = []          # [suma_x, suma_y, n, cuadros_vistos]
    for k, pts in enumerate(cuadros):
        for x, y in pts:
            mejor, dmin = None, RADIO_AGRUPAR
            for g in grupos:
                d = math.hypot(x - g[0] / g[2], y - g[1] / g[2])
                if d < dmin:
                    mejor, dmin = g, d
            if mejor is None:
                grupos.append([x, y, 1, {k}])
            else:
                mejor[0] += x; mejor[1] += y; mejor[2] += 1; mejor[3].add(k)
    n = len(cuadros)
    est = [(g[0] / g[2], g[1] / g[2]) for g in grupos if len(g[3]) >= FRACCION_MIN * n]
    return np.array(est) if est else np.zeros((0, 2))


def transformacion_rigida(src: np.ndarray, dst: np.ndarray):
    """x, y, yaw que llevan src (marco del sensor) a dst (marco del auto), mínimos cuadrados."""
    cs, cd = src.mean(0), dst.mean(0)
    H = (src - cs).T @ (dst - cd)
    yaw = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s], [s, c]])
    t = cd - R @ cs
    return float(t[0]), float(t[1]), yaw


def calibrar(objs: np.ndarray, conos: np.ndarray, guess: Extrinsics, nombre: str):
    """Empareja (con la estimación actual) y ajusta; repite hasta que el emparejamiento no cambia."""
    if len(objs) < 2:
        print(f"{nombre}: solo {len(objs)} objeto(s) estable(s); se necesitan al menos 2 (mejor 4).")
        return None
    e = Extrinsics(guess.x, guess.y, guess.yaw)
    pares_prev = None
    for _ in range(10):
        body = e.to_body(objs)
        pares = []
        usados = set()
        for i, cono in enumerate(conos):
            d = np.hypot(*(body - cono).T)
            for j in np.argsort(d):
                if d[j] > COMPUERTA:
                    break
                if j not in usados:
                    pares.append((j, i)); usados.add(j)
                    break
        if len(pares) < 2:
            print(f"{nombre}: solo {len(pares)} cono(s) emparejado(s) a menos de {COMPUERTA} m. "
                  "Revisa las posiciones medidas o la estimación inicial.")
            return None
        if pares == pares_prev:
            break
        pares_prev = pares
        src = objs[[j for j, _ in pares]]
        dst = conos[[i for _, i in pares]]
        e = Extrinsics(*transformacion_rigida(src, dst))
    res = np.hypot(*(e.to_body(objs[[j for j, _ in pares]]) - conos[[i for _, i in pares]]).T)
    return e, pares, res


def reportar(nombre, prefijo, out, conos, n_objs):
    if out is None:
        return None
    e, pares, res = out
    print(f"\n=== {nombre} ===")
    print(f"  objetos estables: {n_objs}   conos emparejados: {len(pares)} de {len(conos)}")
    for (j, i), r in zip(pares, res):
        marca = "  <-- revisar" if r > 0.20 else ""
        print(f"    cono {i + 1} ({conos[i][0]:+.2f}, {conos[i][1]:+.2f}) m: error {r:.3f} m{marca}")
    ok = res.mean() < 0.10 and res.max() < 0.20
    print(f"  error medio {res.mean():.3f} m, máximo {res.max():.3f} m  ->  {'ACEPTABLE' if ok else 'REVISAR'}")
    print(f"  {prefijo}_X, {prefijo}_Y, {prefijo}_YAW = {e.x:.3f}, {e.y:.3f}, {e.yaw:.4f}"
          f"     # yaw = {math.degrees(e.yaw):+.2f}°")
    return {"x": e.x, "y": e.y, "yaw": e.yaw, "error_medio": float(res.mean()),
            "error_max": float(res.max()), "aceptable": bool(ok),
            "pares": [[int(j), int(i)] for j, i in pares]}


def resolver(cap: dict, conos: np.ndarray) -> dict:
    resultado = {}
    for clave, nombre, prefijo, guess in (
            ("lidar", "LiDAR VLP-16", "LIDAR", Extrinsics(LIDAR_X, LIDAR_Y, LIDAR_YAW)),
            ("camara", "Cámara ZED 2i", "CAMARA", Extrinsics(CAMARA_X, CAMARA_Y, CAMARA_YAW))):
        if not cap.get(clave):
            continue
        objs = objetos_estables(cap[clave])
        r = reportar(nombre, prefijo, calibrar(objs, conos, guess, nombre), conos, len(objs))
        if r is not None:
            resultado[clave] = r
    if resultado:
        print("\nPega en examples/prueba_sombra.py (y en el programa autónomo cuando exista):")
        if "camara" in resultado:
            c = resultado["camara"]
            print(f"CAMARA_X, CAMARA_Y, CAMARA_YAW = {c['x']:.3f}, {c['y']:.3f}, {c['yaw']:.4f}")
        if "lidar" in resultado:
            c = resultado["lidar"]
            print(f"LIDAR_X, LIDAR_Y, LIDAR_YAW = {c['x']:.3f}, {c['y']:.3f}, {c['yaw']:.4f}")
    return resultado


# =============================================================================
# Autoprueba con datos sintéticos (no necesita sensores)
# =============================================================================
def datos_sinteticos(conos: np.ndarray, rng=np.random.default_rng(1)) -> dict:
    verdad = {"lidar": Extrinsics(1.36, -0.04, math.radians(2.5)),
              "camara": Extrinsics(1.60, 0.10, math.radians(-3.0))}
    cap = {}
    for k, e in verdad.items():
        c, s = math.cos(e.yaw), math.sin(e.yaw)
        rel = conos - np.array([e.x, e.y])
        en_sensor = np.column_stack([c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]])
        ruido = 0.02 if k == "lidar" else 0.06
        cuadros = []
        for _ in range(60):
            pts = en_sensor + rng.normal(0, ruido, en_sensor.shape)
            pts = [tuple(p) for p in pts if rng.random() > 0.1]       # a veces no se ve un cono
            if rng.random() < 0.3:
                pts.append(tuple(rng.uniform([2, -6], [14, 6])))       # detección falsa ocasional
            cuadros.append(pts)
        cap[k] = cuadros
    return cap, verdad


def main():
    ap = argparse.ArgumentParser(description="Calibración de la posición del LiDAR y la cámara (2D)")
    ap.add_argument("--conos", default=CONOS_DEFAULT, help='posiciones medidas "x,y;x,y;..." [m], eje trasero')
    ap.add_argument("--duracion", type=float, default=10.0)
    ap.add_argument("--solo", choices=["lidar", "camara"], default=None)
    ap.add_argument("--desde", help="recalcular con una captura guardada (calib_*.json)")
    ap.add_argument("--prueba", action="store_true", help="autoprueba con datos sintéticos")
    a = ap.parse_args()

    conos = np.array([[float(v) for v in par.split(",")] for par in a.conos.split(";") if par.strip()])
    print("Conos medidos (x adelante, y izquierda) desde el eje trasero:")
    for i, (x, y) in enumerate(conos):
        print(f"  {i + 1}: ({x:+.2f}, {y:+.2f}) m")

    if a.prueba:
        cap, verdad = datos_sinteticos(conos)
        res = resolver(cap, conos)
        print("\nVerdad usada en la autoprueba:")
        for k, e in verdad.items():
            got = res.get(k)
            err = "" if got is None else (f"   (calculado {got['x']:.3f}, {got['y']:.3f}, "
                                          f"{math.degrees(got['yaw']):+.2f}°)")
            print(f"  {k}: {e.x:.3f}, {e.y:.3f}, {math.degrees(e.yaw):+.2f}°{err}")
        return

    if a.desde:
        guardado = json.loads(Path(a.desde).read_text())
        cap = guardado["captura"]
    else:
        P = load_default_params()
        cap = capturar(a.duracion, a.solo != "camara", a.solo != "lidar", P)

    res = resolver(cap, conos)
    if not a.desde:
        archivo = Path(f"calib_{datetime.now():%Y%m%d_%H%M%S}.json")
        archivo.write_text(json.dumps({"conos": conos.tolist(), "captura": cap, "resultado": res}))
        print(f"\nCaptura y resultado guardados en {archivo} (recalcula con --desde {archivo})")


if __name__ == "__main__":
    main()