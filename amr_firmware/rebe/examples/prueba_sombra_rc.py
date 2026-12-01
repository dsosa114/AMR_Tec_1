#!/usr/bin/env python3
"""
PRUEBA EN SOMBRA CON CONTROL REMOTO — AMR TEC 1
===============================================
Un operador maneja el vehículo con el control remoto (RC), como siempre. Este script
corre en el JETSON A y muestra EN VIVO, en la pantalla de la computadora:

  * lo que el control remoto está mandando (dirección, acelerador, freno, enable,
    reversa, paros de emergencia) y lo que de verdad hacen los actuadores
    (retroalimentación de dirección y freno), leído del bus CAN;
  * lo que el sistema autónomo HABRÍA mandado en ese mismo instante (EKF, Frenet,
    percepción, planeación, vuelta de 90°, MPC, Master Controller);
  * el estado estimado, el estado del planeador, el acompañante detectado a cada lado,
    la frecuencia de cada sensor y avisos.

NUNCA se envía un comando al vehículo:
  * el bus CAN se abre en modo SOLO ESCUCHA (listen-only): el Jetson no puede poner
    ninguna trama ni un ACK en el bus;
  * el puerto USB del Intérprete (si se usa como respaldo) solo se LEE;
  * la interfaz de hardware del sistema es InterfazSombra (no tiene puerto).

-----------------------------------------------------------------------------------------
CONEXIONES
-----------------------------------------------------------------------------------------

   Transmisor RC (operador)
        |  radio 2.4 GHz
        v
   Receptor RC --SBUS--> RP2040 INTÉRPRETE --+-- CAN 250 kbit/s (CAN-H / CAN-L) --+
                         (CH3 hombre muerto,  |                                     |
                          CH4 modo: 0 = RC,   +--> RP2040 DIRECCIÓN  0x100 -> 0x101 |
                          CH5 enable)         +--> RP2040 FRENO      0x200 -> 0x201 |
                              |               +--> RP2040 TREN MOTRIZ 0x300..0x330  |
                              | USB (respaldo,                                      |
                              | solo lectura)     adaptador USB-CAN (candleLight /  |
                              |                   CANable, gs_usb) o el CAN nativo  |
                              v                   del Jetson + transceptor 3.3 V    |
   RP2040 SENSORES --USB--> +---------------------------------------------------+   |
   (BNO055 + encoder,       |                     JETSON A                      |<--+
    JSON 20 Hz)             |  LiDAR + URDF + ESTE SCRIPT (sistema completo)    |  solo escucha
                            +---------------------------------------------------+
                                     | Ethernet
   LiDAR ---Ethernet---------> [ SWITCH ]
                                     | Ethernet
                            +---------------------------------------------------+
                            |                     JETSON B                      |
   ZED 2i ---USB 3.0------> |  visión: jetson_vision_emisor.py                  |
                            |  -> UDP 5005 a Jetson A: conos (rumbo + profundidad|
                            |     estéreo) y odometría visual (v, w)            |
                            +---------------------------------------------------+

   Botones físicos de paro de emergencia: uno a cada lado del vehículo. Una persona
   camina junto al vehículo para poder presionarlos. El LiDAR la ve; el sistema la
   reconoce como ACOMPAÑANTE (franja lateral junto a la carrocería) y NO la trata como
   obstáculo (no se detiene por ella), pero sí prohíbe cambios de carril hacia su lado.
   Si la persona se pone ENFRENTE del vehículo, es un obstáculo normal.

-----------------------------------------------------------------------------------------
PREPARACIÓN (una sola vez)
-----------------------------------------------------------------------------------------
1) Bus CAN -> Jetson A (opción recomendada: adaptador USB-CAN "candleLight"/CANable):
     - Conecte CAN-H, CAN-L y GND del adaptador al bus del vehículo (par trenzado).
       El bus ya tiene sus resistencias de 120 ohm en los extremos: NO active la del
       adaptador si se conecta en medio del bus con un cable corto.
     - En el Jetson A (el adaptador aparece como can0):
         sudo ip link set can0 down
         sudo ip link set can0 type can bitrate 250000 listen-only on
         sudo ip link set can0 up
         candump can0            # (sudo apt install can-utils) deben verse 100#.., 200#.., 300#..
     - CAN nativo del Jetson: requiere un transceptor externo de 3.3 V (p. ej. SN65HVD230)
       en los pines CAN del header y habilitar el pinmux / módulos (mttcan) según la guía
       de NVIDIA de su modelo; después, los mismos comandos `ip link` de arriba.
     - pip install python-can
   Respaldo sin adaptador (FUENTE_RC = "usb"): conecte el USB del Intérprete al Jetson A.
     El Intérprete imprime en modo RC una línea cada 500 ms (2 Hz) con DIR, FB, VEL, BRK,
     EN; el script solo la lee. Es más lento y no trae freno real ni emergencias.

2) Nodo de sensores (BNO055 + encoder) -> USB -> Jetson A. Puerto en
   prueba_sombra.PUERTO_SENSORES. Use nombres fijos: ls /dev/serial/by-id/
   (el Intérprete y el de sensores son ambos RP2040: no confíe en ttyACM0/ttyACM1).

3) Red (todos al mismo switch, IP fija, misma subred):
     Jetson A  IP_JETSON_A  (este script)
     Jetson B  IP_JETSON_B  (visión, ZED 2i)
     LiDAR     IP_LIDAR     (según el fabricante)                         PENDIENTE
   Ejemplo (en cada Jetson, cambie la IP):
     sudo nmcli con mod "Wired connection 1" ipv4.method manual \\
          ipv4.addresses 192.168.1.10/24
     sudo nmcli con up "Wired connection 1"
     ping 192.168.1.11
   Si los Jetson se conectan directo entre sí con una segunda interfaz, use otra subred
   para ese enlace y ponga esa IP en jetson_vision_emisor.py --destino.
   Reloj: no se requiere sincronizar relojes; el Jetson B envía la EDAD de cada cuadro
   ("latency") y el Jetson A la resta a su hora de llegada. (Para comparar bitácoras
   entre equipos, active chrony/NTP.)

4) LiDAR Velodyne VLP-16 -> switch -> Jetson A.
     - De fábrica el VLP-16 tiene IP 192.168.1.201 y manda sus paquetes por UDP al
       puerto 2368 (posición: 8308). El Jetson A debe estar en 192.168.1.x (ya lo está).
       En su página web (http://192.168.1.201) revise: modo de retorno "Strongest" o
       "Last" (no "Dual"), RPM 600 (10 Hz) y la IP de destino (Host IP) = IP_JETSON_A
       o broadcast.
     - FUENTE_LIDAR = "velodyne_udp" (recomendado, sin ROS): este script decodifica los
       paquetes directamente. NO corra al mismo tiempo el driver de ROS 2 si el VLP-16
       envía a una IP específica (dos programas en el puerto 2368 se reparten los
       paquetes); con destino broadcast sí pueden convivir.
     - FUENTE_LIDAR = "ros2_nube": si ya corre el driver de ROS 2 (paquete `velodyne`):
         source /opt/ros/<distro>/setup.bash
         ros2 launch velodyne velodyne-all-nodes-VLP16-launch.py
       y el script se suscribe a /velodyne_points (sensor_msgs/PointCloud2).
     - De la nube 3D se toma la franja LIDAR_ALTURA_MIN..MAX SOBRE EL PISO (usa la altura
       de montaje LIDAR_ALTURA de prueba_sombra.py o la del URDF), se quitan los puntos
       que caen sobre el propio vehículo y se agrupa en 2D.
     - Verifique la orientación: un objeto al frente debe salir con x > 0, y a la
       izquierda con y > 0; si no, corrija LIDAR_YAW (o el URDF).

5) Posición de los sensores (el marco del sistema es el EJE TRASERO, x adelante, y izq.):
     - Si URDF_RUTA apunta a amr.urdf.xacro del repositorio AMR_Tec_1 (Jetson A), de ahí
       salen la distancia entre ejes, el radio de rueda y la posición de la cámara
       (ZED_link + 6 cm al lente izquierdo). El eje trasero y la dirección de avance se
       calculan con las juntas de las ruedas, así que no importa que el base_link de ese
       URDF tenga +Y hacia adelante y +X a la derecha (exportación de SolidWorks).
     - Use el .xacro: el amr.urdf generado del repositorio no tiene la junta
       base_footprint -> base_link.
     - El LiDAR SIEMPRE sale de LIDAR_X/Y y LIDAR_ALTURA (= ALTURA_AMR + LIDAR_SOBRE_AMR)
       de prueba_sombra.py: va montado sobre los Jetson y el switch, que no están en el URDF.
     - Sin URDF_RUTA se usan CAMARA_* de prueba_sombra.py (mismos valores).

6) Jetson B: ver examples/jetson_vision_emisor.py (ZED SDK + detector de conos).

Las MEDIDAS DEL VEHÍCULO se editan en las primeras líneas de prueba_sombra.py
(una sola fuente para las dos pruebas en sombra).

-----------------------------------------------------------------------------------------
CÓMO CORRERLO
-----------------------------------------------------------------------------------------
   En el Jetson B:   python3 examples/jetson_vision_emisor.py --destino 192.168.1.10
   En el Jetson A:   python3 examples/prueba_sombra_rc.py
       opciones:  --rc can|usb            fuente de los comandos del control remoto
                  --camara udp|virtual|ninguna
                  --lidar velodyne_udp|ros2_nube|ros2_scan|udp|ninguno
                  --grafica               ventana con gráficas en vivo (requiere pantalla;
                                          por SSH use `ssh -X` o solo la terminal)
                  --replay LOG/raw.jsonl  repetir una prueba grabada (sin vehículo)
   Procedimiento:
     1. Transmisor encendido, CH4 al CENTRO (modo RC), CH5 enable, CH3 (hombre muerto)
        presionado por el operador. Acompañante junto al vehículo al alcance del botón.
     2. Arranque el script con el vehículo QUIETO (el rumbo inicial del IMU se promedia
        durante el primer segundo).
     3. ANTES DE AVANZAR, mueva las palancas: la columna "CONTROL REMOTO" debe seguirlas
        (dirección, acelerador, freno). Si dice "SIN DATOS RC", revise el CAN.
     4. Maneje. Ctrl+C para terminar: se guardan bitácoras, resumen y gráficas.

-----------------------------------------------------------------------------------------
SALIDA (CARPETA_SALIDA/<fecha_hora>/ de prueba_sombra.py)
-----------------------------------------------------------------------------------------
   raw.jsonl      todo lo recibido (sensores, RC/CAN, cámara, LiDAR) -> --replay
   pasos.csv      estado estimado y comandos del sistema (10 Hz)
   rc.csv         comandos del control remoto vs. los del sistema, por paso
   eventos.json   estados, maniobras, vueltas, acompañante, paros que habría hecho
   resumen.json   métricas (incluye comparación RC vs. sistema)
   sombra.png, sombra_rc.png   gráficas
"""
# =============================================================================
# CONFIGURACIÓN DE ESTA PRUEBA  (las medidas del vehículo están en prueba_sombra.py)
# =============================================================================
FUENTE_RC = "can"                # "can" (recomendado, 50 Hz) | "usb" (respaldo, 2 Hz)
CAN_INTERFAZ = "socketcan"       # adaptador gs_usb/candleLight o CAN nativo del Jetson
CAN_CANAL = "can0"
CAN_BITRATE = 250000             # bit/s del bus del AMR (firmware CAN_BAUDRATE)
PUERTO_INTERPRETE = "/dev/serial/by-id/CAMBIAR-interprete"   # solo para FUENTE_RC = "usb"

FUENTE_CAMARA = "udp"            # "udp" (Jetson B) | "virtual" | "ninguna"
FUENTE_LIDAR = "velodyne_udp"    # "velodyne_udp" | "ros2_nube" | "ros2_scan" | "udp" | "ninguno"
PUERTO_VELODYNE = 2368           # datos del VLP-16
LIDAR_TOPICO_SCAN = "/scan"
LIDAR_TOPICO_NUBE = "/velodyne_points"
LIDAR_ALTURA_MIN, LIDAR_ALTURA_MAX = 0.10, 1.80   # franja SOBRE EL PISO usada de la nube [m]
PUERTO_UDP_LIDAR = 5006
MAX_DT_CAMARA_LIDAR = 0.15       # [s] cuadro de cámara y barrido de LiDAR que se fusionan

URDF_RUTA = None                 # p. ej. "~/amr_ws/src/AMR_Tec_1/amr_description/urdf/amr.urdf.xacro"
URDF_SUELO = "base_footprint"    # enlace al nivel del piso
URDF_ENLACE_CAMARA = "ZED_link"
ZED_OJO_IZQUIERDO_Y = 0.06       # el SDK de la ZED mide desde el lente izquierdo (línea base 12 cm)

IP_JETSON_A = "192.168.1.10"     # este equipo (documentación; el UDP escucha en todas)
IP_JETSON_B = "192.168.1.11"     # visión
IP_LIDAR = "192.168.1.201"       # Velodyne VLP-16 (IP de fábrica)

PANTALLA_HZ = 5.0                # refresco del tablero en la terminal
GRAFICA_HZ = 2.0                 # refresco de la ventana de gráficas (--grafica)
VENTANA_GRAFICA_S = 30.0         # segundos visibles en las gráficas en vivo
RC_VIGENCIA_S = 0.3              # datos RC más viejos se consideran perdidos (USB: 1.2 s)

# Con los comandos reales del RC el EKF conoce la entrada: menos ruido de proceso que en
# prueba_sombra.py (los mapas lineales de actuadores siguen PENDIENTES de calibrar)
EKF_SIGMA_A_RC = 0.5
EKF_SIGMA_DELTA_RC = 0.05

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
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import prueba_sombra as ps                                                    # noqa: E402
from rebe.control import (CanBusMonitor, EstopParams, PhysicalStopDetector,   # noqa: E402
                          RcState, parse_interpreter_debug)
from rebe.frenet import Extrinsics                                            # noqa: E402
from rebe.perception import cluster_scan                                      # noqa: E402
from rebe.perception.velodyne import CloudFilter, Vlp16Assembler, pointcloud2_to_xyz   # noqa: E402


# =============================================================================
# Master en sombra que usa los comandos REALES del control remoto como entrada del EKF
# =============================================================================
class MasterSombraRC(ps.MasterSombra):
    rc_cmd = None        # (delta [rad], a [m/s^2], t)
    rc_vigencia = RC_VIGENCIA_S

    def _finish(self, t, cmd, u, status, ms, info):
        st = super()._finish(t, cmd, u, status, ms, info)   # (pone entrada "desconocida")
        if self.rc_cmd is not None and t - self.rc_cmd[2] <= self.rc_vigencia:
            self.ekf.set_command(np.array(self.rc_cmd[:2]))
        return st


def geometria_urdf():
    """Geometría del URDF (o None). Resuelve el base_link rotado con las juntas de las ruedas."""
    if not URDF_RUTA:
        return None
    from rebe.config.urdf import vehicle_geometry_from_urdf
    return vehicle_geometry_from_urdf(str(Path(URDF_RUTA).expanduser()), ground_link=URDF_SUELO)


def extrinsecos():
    """(cámara, LiDAR, altura del LiDAR sobre el piso), todo respecto al eje trasero."""
    lid = Extrinsics(ps.LIDAR_X, ps.LIDAR_Y, ps.LIDAR_YAW)          # montaje real (no está en el URDF)
    g = geometria_urdf()
    if g is not None:
        from rebe.config.urdf import extrinsics_in_body
        # los enlaces de sensores del URDF heredan los ejes CAD (x a la derecha); el SDK de la
        # ZED entrega x hacia adelante -> yaw de los datos = 0
        cam = extrinsics_in_body(str(Path(URDF_RUTA).expanduser()), URDF_ENLACE_CAMARA, g,
                                 lateral_offset=ZED_OJO_IZQUIERDO_Y, data_yaw=0.0)
    else:
        cam = Extrinsics(ps.CAMARA_X, ps.CAMARA_Y, ps.CAMARA_YAW)
    return cam, lid, ps.LIDAR_ALTURA


def filtro_nube(P):
    """Nube 3D del VLP-16 -> clusters 2D (sin piso ni puntos del propio vehículo)."""
    _, lid, h = extrinsecos()
    f = CloudFilter(lidar_height=h, z_min_ground=LIDAR_ALTURA_MIN, z_max_ground=LIDAR_ALTURA_MAX)
    return lambda xyz: [{"x": c.x, "y": c.y, "extent": c.extent, "n": c.n_points}
                        for c in f.clusters(xyz, lid, P.vehicle)]


# =============================================================================
# Sesión: añade RC/CAN, cámara (Jetson B) y LiDAR (Jetson A) a la sesión en sombra
# =============================================================================
class SesionSombraRC(ps.SesionSombra):
    def __init__(self, P, fuente_camara, fuente_lidar, salida, grabar_raw, fuente_rc="can"):
        P.ekf.sigma_a, P.ekf.sigma_delta_cmd = EKF_SIGMA_A_RC, EKF_SIGMA_DELTA_RC
        base = {"udp": "udp", "virtual": "virtual"}.get(fuente_camara, "ninguna")
        if fuente_lidar != "ninguno" and base == "ninguna":
            base = "udp"                        # el corredor de conos viene del LiDAR
        super().__init__(P, base, salida, grabar_raw, master_cls=MasterSombraRC)
        cam_ext, lid_ext, _ = extrinsecos()
        self.master.fusion.cam, self.master.fusion.lid = cam_ext, lid_ext
        self.master.fusion.p.max_dt = MAX_DT_CAMARA_LIDAR
        self.master.rc_vigencia = RC_VIGENCIA_S if fuente_rc == "can" else 1.2
        self.fuente_rc, self.fuente_camara, self.fuente_lidar = fuente_rc, fuente_camara, fuente_lidar
        self.rc = {}                            # último estado RC (campos de RcState)
        self.t_rc = -math.inf
        self.rc_delta_a = (0.0, 0.0)
        self._cam_ultimo = None                 # (t_captura, detecciones)
        # paro físico inferido con el acelerador del RC (solo aviso; el humano maneja)
        self.paro = PhysicalStopDetector(EstopParams(), P.mapping.throttle_t0, P.vehicle.a_coast)
        self.paro_eventos = 0
        self.tasas = {k: deque(maxlen=60) for k in ("sensores", "rc", "camara", "lidar")}
        self.hist = deque(maxlen=int(VENTANA_GRAFICA_S * P.rates.control) + 5)
        self.rc_f = open(salida / "rc.csv", "w", newline="")
        self.rc_csv = csv.writer(self.rc_f)
        self.rc_csv.writerow(["t", "rc_dir_pct", "rc_freno_pct", "rc_acel_pct", "rc_enable", "rc_reversa",
                              "rc_emerg_motriz", "rc_emerg_dir", "fb_dir_pct", "fb_freno_pct",
                              "rc_delta", "rc_a", "sis_dir_pct", "sis_freno_pct", "sis_acel_pct",
                              "sis_delta", "sis_a", "estado", "v_est",
                              "acompanante_izq", "acompanante_der"])

    # ------------------------------------------------------------ eventos
    def evento(self, t, fuente, datos):
        if fuente in self.tasas:
            self.tasas[fuente].append(t)
        if fuente == "rc":
            if self.raw is not None:
                self.raw.write(json.dumps({"t": round(t, 4), "src": "rc", "data": datos}) + "\n")
            self.ticks_hasta(t)
            self._rc(t, datos)
        elif fuente == "camara":
            if self.raw is not None:
                self.raw.write(json.dumps({"t": round(t, 4), "src": "camara", "data": datos}) + "\n")
            self.ticks_hasta(t)
            self._camara(t, datos)
        elif fuente == "lidar":
            if self.raw is not None:
                self.raw.write(json.dumps({"t": round(t, 4), "src": "lidar", "data": datos}) + "\n")
            self.ticks_hasta(t)
            self._lidar(t, datos)
        else:
            super().evento(t, fuente, datos)
            if fuente == "sensores" and "pulsos" in datos:
                self.paro.add_speed(t, self._v_enc)
            elif fuente == "percepcion" and "vo" in datos:
                self.paro.add_speed(t, float(datos["vo"]["v"]))

    def _rc(self, t, d):
        m = self.master
        self.rc.update(d)
        self.t_rc = t
        v = float(m.ekf.x[3])
        rc = self.rc
        if all(k in rc for k in ("steer_pct", "brake_pct", "throttle_pct")):
            self.rc_delta_a = m.mapper.inverse(rc["steer_pct"], rc["brake_pct"], rc["throttle_pct"], v,
                                               rc.get("enable", 1), rc.get("emerg_drive", 0))
            m.rc_cmd = (*self.rc_delta_a, t)
        if "steer_fb_pct" in d:                 # posición real de la dirección (0x101) -> EKF
            m.on_steering_feedback(float(d["steer_fb_pct"]), max(t, m.ekf.t))

    def _camara(self, t, d):
        lat = float(d.get("latency", 0.0))
        tc = max(t - lat, self.master.ekf.t)
        cam, _ = ps.percepcion_desde_json({"camera": d.get("camera", [])}, tc)
        if "vo" in d:                           # odometría visual de la ZED 2i
            self.master.on_visual_odometry(float(d["vo"]["v"]), float(d["vo"]["w"]), tc)
            self.paro.add_speed(tc, float(d["vo"]["v"]))
        self._cam_ultimo = (tc, cam)
        if self.fuente_lidar == "ninguno":
            self.master.on_perception(cam, [], tc)
            self.n_percepcion += 1

    def _lidar(self, t, d):
        lat = float(d.get("latency", 0.0))
        tl = max(t - lat, self.master.ekf.t)
        _, lid = ps.percepcion_desde_json({"lidar": d.get("lidar", [])}, tl)
        cam = []
        if self._cam_ultimo is not None and abs(self._cam_ultimo[0] - tl) <= MAX_DT_CAMARA_LIDAR:
            cam = [c for c in self._cam_ultimo[1]]
            for c in cam:
                c.t = tl                        # mismo cuadro para la fusión
        self.master.on_perception(cam, lid, tl)
        self.n_percepcion += 1

    # ------------------------------------------------------------ por paso de control
    def _paso(self, t):
        super()._paso(t)
        st = self.master.log[-1]
        rc, c = self.rc, st.cmd
        fresco = t - self.t_rc <= self.master.rc_vigencia
        if fresco and "throttle_pct" in rc:
            thr = float(rc["throttle_pct"])
            if self.paro.latched and thr <= self.P.mapping.throttle_t0:
                self.paro.rearm()               # el operador soltó el acelerador
            elif self.paro.update(t, thr, self.rc_delta_a[1]) and self.paro.t_latched == t:
                self.master.events.append((t, "posible_paro_fisico", self.paro.reason))
                self.paro_eventos += 1
        g = lambda k: rc.get(k, "") if fresco else ""
        esc = self.master.escort.status
        self.rc_csv.writerow([f"{t:.3f}", g("steer_pct"), g("brake_pct"), g("throttle_pct"), g("enable"),
                              g("reverse"), g("emerg_drive"), g("emerg_steer"), g("steer_fb_pct"),
                              g("brake_fb_pct"),
                              f"{self.rc_delta_a[0]:.4f}" if fresco else "",
                              f"{self.rc_delta_a[1]:.3f}" if fresco else "",
                              c.steer_pct, c.brake_pct, c.throttle_pct, f"{st.u[0]:.4f}", f"{st.u[1]:.3f}",
                              st.state, f"{st.x[3]:.3f}", int(esc.present["left"]), int(esc.present["right"])])
        self.hist.append((t, rc.get("steer_pct", np.nan) if fresco else np.nan, c.steer_pct,
                          rc.get("throttle_pct", np.nan) if fresco else np.nan,
                          rc.get("brake_pct", np.nan) if fresco else np.nan,
                          c.throttle_pct, c.brake_pct, float(st.x[3]), *self.master.pose_arranque()[:2]))

    def tasa(self, k, ahora):
        q = [x for x in self.tasas[k] if ahora - x <= 2.0]
        return len(q) / 2.0

    def cerrar(self):
        super().cerrar()
        self.rc_f.close()


# =============================================================================
# Fuentes en vivo (hilos -> cola de eventos con la hora de llegada)
# =============================================================================
class FuenteRC:
    """Lee el RC del bus CAN (solo escucha) o del USB del Intérprete (solo lectura)."""

    def __init__(self, modo, t0):
        self.modo, self.t0 = modo, t0
        self.estado = RcState(source=modo)
        self.error = None
        self._mon = None
        self._alto = threading.Event()
        self._version = 0
        self._version_enviada = -1

    def iniciar(self):
        if self.modo == "can":
            self._mon = CanBusMonitor(CAN_INTERFAZ, CAN_CANAL, CAN_BITRATE, on_update=self._cambio,
                                      t0=self.t0).start()
            self.estado = self._mon.state
            self.error = self._mon.error
        else:
            threading.Thread(target=self._usb, daemon=True).start()
        return self

    def _cambio(self, nombre, valor, t):
        self._version += 1

    def _usb(self):
        import serial
        try:
            ser = serial.Serial(PUERTO_INTERPRETE, 115200, timeout=0.2)   # SOLO LECTURA
        except Exception as e:
            self.error = f"No se pudo abrir {PUERTO_INTERPRETE}: {e}"
            return
        while not self._alto.is_set():
            linea = ser.readline().decode("ascii", "ignore")
            d = parse_interpreter_debug(linea) if linea else None
            if d:
                t = time.monotonic() - self.t0
                for k, v in d.items():
                    self.estado.set(k, v, t)
                self._version += 1
        ser.close()

    def instantanea(self):
        """Evento 'rc' si hubo datos nuevos desde la última vez (se llama a 20 Hz)."""
        if self._version == self._version_enviada or not self.estado.values:
            return None
        self._version_enviada = self._version
        return dict(self.estado.values)

    def frames(self):
        return self._mon.frames if self._mon else sum(self.estado.counts.values())

    def detener(self):
        self._alto.set()
        if self._mon:
            self._mon.stop()


def hilo_udp(cola, t0, alto, puerto, fuente):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", puerto))
    s.settimeout(0.2)
    while not alto.is_set():
        try:
            msg, _ = s.recvfrom(65535)
            cola.put((time.monotonic() - t0, fuente, json.loads(msg.decode())))
        except socket.timeout:
            continue
        except ValueError:
            pass
    s.close()


def _clusters_json(r, a):
    return {"lidar": [{"x": c.x, "y": c.y, "extent": c.extent, "n": c.n_points}
                      for c in cluster_scan(r, a, max_range=20.0)]}


def hilo_velodyne(cola, t0, alto, filtro):
    """Paquetes UDP del VLP-16 (puerto 2368) -> vuelta completa -> clusters 2D."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    s.bind(("", PUERTO_VELODYNE))
    s.settimeout(0.5)
    ens = Vlp16Assembler()
    while not alto.is_set():
        try:
            pkt, _ = s.recvfrom(2048)
        except socket.timeout:
            continue
        xyz = ens.add(pkt)
        if xyz is not None:
            cola.put((time.monotonic() - t0, "lidar", {"lidar": filtro(xyz)}))
    s.close()


def hilo_lidar_ros2(cola, t0, alto, modo, filtro=None):
    """Suscriptor ROS 2 (opcional) en el Jetson A: LaserScan o PointCloud2 -> clusters."""
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
    except ImportError:
        cola.put((time.monotonic() - t0, "error", "rclpy no disponible: haga `source /opt/ros/<distro>/setup.bash`"))
        return
    rclpy.init()
    nodo = Node("rebe_sombra_lidar")
    if modo == "ros2_scan":
        from sensor_msgs.msg import LaserScan

        def cb(msg):
            r = np.asarray(msg.ranges, float)
            a = msg.angle_min + msg.angle_increment * np.arange(r.size)
            cola.put((time.monotonic() - t0, "lidar", _clusters_json(r, a)))
        nodo.create_subscription(LaserScan, LIDAR_TOPICO_SCAN, cb, qos_profile_sensor_data)
    else:
        from sensor_msgs.msg import PointCloud2

        def cb(msg):
            cola.put((time.monotonic() - t0, "lidar", {"lidar": filtro(pointcloud2_to_xyz(msg))}))
        nodo.create_subscription(PointCloud2, LIDAR_TOPICO_NUBE, cb, qos_profile_sensor_data)
    while not alto.is_set() and rclpy.ok():
        rclpy.spin_once(nodo, timeout_sec=0.1)
    nodo.destroy_node()
    rclpy.shutdown()


# =============================================================================
# Pantalla: tablero en la terminal (funciona por SSH)
# =============================================================================
def _barra(v, ancho=24, centro=None):
    if v is None or v == "" or (isinstance(v, float) and math.isnan(v)):
        return "[" + "?" * ancho + "]"
    k = int(round(np.clip(float(v), 0, 100) / 100 * (ancho - 1)))
    b = [" "] * ancho
    if centro is not None:
        b[int(round(centro / 100 * (ancho - 1)))] = "|"
        for i in range(min(k, int(round(centro / 100 * (ancho - 1)))),
                       max(k, int(round(centro / 100 * (ancho - 1)))) + 1):
            b[i] = "=" if b[i] != "|" else "|"
        b[k] = "O"
    else:
        for i in range(k + 1 if float(v) > 0 else 0):
            b[i] = "#"
    return "[" + "".join(b) + "]"


def _txt(v) -> str:
    return "—" if v is None or v == "" else str(v)


def tablero(ses: SesionSombraRC, fuente_rc: FuenteRC | None, ahora: float) -> str:
    m = ses.master
    st = m.log[-1] if m.log else None
    rc = ses.rc
    fresco = ahora - ses.t_rc <= m.rc_vigencia + 0.2
    c0 = m.p.mapping.steer_c0
    L = []
    L.append("=" * 92)
    L.append(f" PRUEBA EN SOMBRA CON CONTROL REMOTO — NO SE ENVÍA NINGÚN COMANDO        t = {ahora:7.1f} s")
    src = fuente_rc.estado.source if fuente_rc else "replay"
    L.append(f" RC: {src}   tramas: {fuente_rc.frames() if fuente_rc else '-'}   "
             f"{'OK' if fresco else 'SIN DATOS RC'}")
    L.append("=" * 92)
    L.append(f" {'':18s}{'CONTROL REMOTO (operador)':36s}{'SISTEMA (habría enviado)':36s}")
    sis = st.cmd if st else None
    g = lambda k: rc.get(k) if fresco else None
    fb = rc.get("steer_fb_pct") if fresco else None
    L.append(f" {'Dirección %':18s}{_barra(g('steer_pct'), centro=c0)} {_txt(g('steer_pct')):>4s}"
             f"   {_barra(sis.steer_pct if sis else None, centro=c0)} {sis.steer_pct if sis else '':>4}")
    L.append(f" {'  real (0x101)':18s}{_barra(fb, centro=c0)} {_txt(fb):>4s}")
    L.append(f" {'Acelerador %':18s}{_barra(g('throttle_pct'))} {_txt(g('throttle_pct')):>4s}"
             f"   {_barra(sis.throttle_pct if sis else None)} {sis.throttle_pct if sis else '':>4}")
    L.append(f" {'Freno %':18s}{_barra(g('brake_pct'))} {_txt(g('brake_pct')):>4s}"
             f"   {_barra(sis.brake_pct if sis else None)} {sis.brake_pct if sis else '':>4}")
    L.append(f" {'  real (0x201)':18s}{_barra(g('brake_fb_pct'))} {_txt(g('brake_fb_pct')):>4s}")
    d_rc, a_rc = ses.rc_delta_a
    if st:
        L.append(f" {'δ [rad] / a':18s}{d_rc:+.3f} / {a_rc:+.2f} m/s²{'':16s}{st.u[0]:+.3f} / {st.u[1]:+.2f} m/s²")
    L.append(f" {'Enable/Reversa':18s}EN={_txt(g('enable'))}  REV={_txt(g('reverse'))}  "
             f"paro motriz={_txt(g('emerg_drive'))}  paro dirección={_txt(g('emerg_steer'))}"
             + (f"  modo={rc.get('mode')}" if 'mode' in rc else ""))
    L.append("-" * 92)
    if st:
        x, sd = st.x, st.std
        L.append(f" Estado: {st.state:7s}  plan d_f={'' if st.d_f is None else f'{st.d_f:+.2f}'}  "
                 f"MPC {st.mpc_status} {st.mpc_ms:.1f} ms   esquina: "
                 f"{m.behavior.last_corner.status if m.behavior.last_corner else '-'}"
                 + (f"   VUELTA {'izq' if m.behavior.turn.direction > 0 else 'der'} R={m.behavior.turn.cand.radius:.1f}"
                    if m.turning else ""))
        L.append(f" EKF: s={x[0]:6.2f} m  d={x[1]:+.2f}±{sd[1]:.2f} m  e_psi={x[2]:+.3f}  "
                 f"v={x[3]:.2f} m/s  δ={x[4]:+.3f}  sesgo gyro={x[5]:+.4f}")
        px, py, pp = m.pose_arranque()
        L.append(f" Pose desde el arranque: x={px:6.2f}  y={py:+6.2f}  rumbo={math.degrees(pp):+6.1f}°   "
                 f"objetos en mapa: {len(m.objects.objects)}")
    esc = m.escort.status
    fmt = lambda s: (f"SÍ ({esc.gap[s]:.2f} m)" if esc.present[s] else "no")
    L.append(f" Acompañante:  izquierda {fmt('left'):12s}  derecha {fmt('right')}")
    L.append(f" Tasas [Hz]: sensores {ses.tasa('sensores', ahora):4.1f}  RC {ses.tasa('rc', ahora):4.1f}  "
             f"cámara {ses.tasa('camara', ahora):4.1f}  LiDAR {ses.tasa('lidar', ahora):4.1f}")
    avisos = []
    if not fresco:
        avisos.append("SIN DATOS DEL CONTROL REMOTO (revise CAN/USB)")
    if fuente_rc and fuente_rc.error:
        avisos.append(fuente_rc.error)
    if ses.paro.latched:
        avisos.append("POSIBLE PARO FÍSICO (botón de emergencia / motor sin potencia): " + ses.paro.reason)
    if fresco and rc.get("emerg_drive"):
        avisos.append("PARO MOTRIZ ACTIVO (0x210)")
    if fresco and rc.get("enable") == 0:
        avisos.append("ENABLE = 0")
    if fresco and rc.get("reverse"):
        avisos.append("REVERSA: el sistema autónomo no maneja en reversa")
    if 'mode' in rc and rc.get('mode') != "RC":
        avisos.append(f"el Intérprete está en modo {rc.get('mode')} (CH4 al centro = RC)")
    if ses.tasa("sensores", ahora) < 5:
        avisos.append("nodo de sensores sin datos o lento")
    if st and st.mpc_status in ("tracking_lost", "no_escort"):
        avisos.append(f"el sistema se habría detenido: {st.mpc_status}")
    if st and st.emergency:
        avisos.append("el sistema habría frenado de EMERGENCIA")
    L.append(" Avisos: " + (" | ".join(avisos) if avisos else "ninguno"))
    L.append("=" * 92)
    return "\n".join(L)


class GraficaEnVivo:
    """Ventana opcional (matplotlib) con las señales del RC vs. el sistema y la vista superior."""

    def __init__(self):
        import matplotlib.pyplot as plt
        self.plt = plt
        plt.ion()
        self.fig, ax = plt.subplots(2, 2, figsize=(13, 7.5))
        self.ax = ax.ravel()
        self.fig.canvas.manager.set_window_title("AMR — prueba en sombra con control remoto")

    def actualizar(self, ses: SesionSombraRC):
        if not ses.hist:
            return
        H = np.array(ses.hist, dtype=float)
        t = H[:, 0]
        a = self.ax
        for x in a:
            x.cla()
        a[0].plot(t, H[:, 1], label="RC"); a[0].plot(t, H[:, 2], label="sistema")
        a[0].axhline(ses.P.mapping.steer_c0, color="0.7", lw=0.8)
        a[0].set_title("Dirección % (0 = izq, 100 = der)"); a[0].legend(loc="upper left"); a[0].set_ylim(0, 100)
        a[1].plot(t, H[:, 3], label="acel RC"); a[1].plot(t, H[:, 5], "--", label="acel sistema")
        a[1].plot(t, H[:, 4], label="freno RC"); a[1].plot(t, H[:, 6], "--", label="freno sistema")
        a[1].set_title("Acelerador / freno %"); a[1].legend(loc="upper left", fontsize=8); a[1].set_ylim(0, 100)
        a[2].plot(t, H[:, 7]); a[2].set_title("Velocidad estimada [m/s]")
        a[3].plot(H[:, 8], H[:, 9], color="#2a6fdb")
        m = ses.master
        X, Y, P_ = m._marco
        c, s = math.cos(P_), math.sin(P_)
        for o in m.objects.objects:
            ox, oy = X + c * o.x - s * o.y, Y + s * o.x + c * o.y
            a[3].plot(ox, oy, "^" if o.kind == "cone" else "s", color="#f39c12" if o.kind == "cone" else "k", ms=5)
        a[3].plot(H[-1, 8], H[-1, 9], "o", color="#c0392b")
        a[3].set_aspect("equal", adjustable="datalim"); a[3].set_title(f"Vista superior — {m.state.value}")
        self.fig.tight_layout()
        self.plt.pause(0.001)


# =============================================================================
# Ejecución en vivo / replay
# =============================================================================
def correr_en_vivo(P, args, salida):
    print(__doc__.split("-----")[0])
    ses = SesionSombraRC(P, args.camara, args.lidar, salida, True, args.rc)
    cola, alto, t0 = queue.Queue(), threading.Event(), time.monotonic()
    rc = FuenteRC(args.rc, t0).iniciar()
    hilos = [threading.Thread(target=ps.hilo_serial, args=(cola, t0, alto), daemon=True)]
    if args.camara == "udp":
        hilos.append(threading.Thread(target=hilo_udp, args=(cola, t0, alto, ps.PUERTO_UDP_PERCEPCION, "camara"),
                                      daemon=True))
    if args.lidar == "velodyne_udp":
        hilos.append(threading.Thread(target=hilo_velodyne, args=(cola, t0, alto, filtro_nube(P)), daemon=True))
    elif args.lidar in ("ros2_scan", "ros2_nube"):
        hilos.append(threading.Thread(target=hilo_lidar_ros2, args=(cola, t0, alto, args.lidar, filtro_nube(P)),
                                      daemon=True))
    elif args.lidar == "udp":
        hilos.append(threading.Thread(target=hilo_udp, args=(cola, t0, alto, PUERTO_UDP_LIDAR, "lidar"),
                                      daemon=True))
    for h in hilos:
        h.start()
    graf = GraficaEnVivo() if args.grafica else None
    t_rc = t_pant = t_graf = 0.0
    try:
        while time.monotonic() - t0 < args.duracion:
            try:
                t, src, datos = cola.get(timeout=0.02)
                if src == "error":
                    print("ERROR:", datos)
                else:
                    ses.evento(t, src, datos)
            except queue.Empty:
                pass
            ahora = time.monotonic() - t0
            if ahora - t_rc >= 0.05:                       # RC a 20 Hz hacia la sesión
                t_rc = ahora
                snap = rc.instantanea()
                if snap is not None:
                    ses.evento(ahora, "rc", snap)
                elif ses.n_sensores <= 0:
                    ses.ticks_hasta(ahora)                 # sin sensores: el tablero sigue vivo
            if ahora - t_pant >= 1.0 / PANTALLA_HZ:
                t_pant = ahora
                sys.stdout.write("\033[H\033[J" + tablero(ses, rc, ahora) + "\n")
                sys.stdout.flush()
            if graf is not None and ahora - t_graf >= 1.0 / GRAFICA_HZ:
                t_graf = ahora
                graf.actualizar(ses)
    except KeyboardInterrupt:
        print("\nDetenido por el usuario.")
    finally:
        alto.set()
        rc.detener()
        ses.cerrar()
    return ses


def correr_replay(P, archivo, args, salida, mostrar=False):
    ses = SesionSombraRC(P, args.camara, args.lidar, salida, False, args.rc)
    with open(archivo) as f:
        for linea in f:
            e = json.loads(linea)
            if e["src"] == "camara" and args.camara != "udp":
                continue
            if e["src"] == "lidar" and args.lidar == "ninguno":
                continue
            ses.evento(float(e["t"]), e["src"], e["data"])
    ses.cerrar()
    if mostrar and ses.master.log:
        print(tablero(ses, None, ses.master.log[-1].t))
    return ses


# =============================================================================
# Resumen RC vs. sistema
# =============================================================================
def reporte_rc(ses: SesionSombraRC):
    ps.reporte(ses)
    with open(ses.salida / "rc.csv") as f:
        filas = list(csv.DictReader(f))
    con = [r for r in filas if r["rc_dir_pct"] != "" and float(r["v_est"]) > 0.2
           and r["estado"] not in ("WAIT",)]
    res = json.loads((ses.salida / "resumen.json").read_text())
    res["rc"] = {"pasos_con_datos_rc": sum(r["rc_dir_pct"] != "" for r in filas),
                 "pasos_sin_datos_rc": sum(r["rc_dir_pct"] == "" for r in filas)}
    if len(con) > 5:
        dr = np.array([float(r["rc_dir_pct"]) for r in con]); ds = np.array([float(r["sis_dir_pct"]) for r in con])
        fr = np.array([float(r["rc_freno_pct"]) > 0 for r in con]); fs = np.array([int(r["sis_freno_pct"]) > 0 for r in con])
        ar = np.array([float(r["rc_acel_pct"]) > 0 for r in con]); as_ = np.array([int(r["sis_acel_pct"]) > 0 for r in con])
        res["rc"].update({
            "direccion_rms_diferencia_pct": round(float(np.sqrt(np.mean((dr - ds) ** 2))), 2),
            "direccion_correlacion": (round(float(np.corrcoef(dr, ds)[0, 1]), 3)
                                      if dr.std() > 1e-6 and ds.std() > 1e-6 else None),
            "coinciden_freno_pct_tiempo": round(100.0 * float(np.mean(fr == fs)), 1),
            "coinciden_acelerador_pct_tiempo": round(100.0 * float(np.mean(ar == as_)), 1),
            "muestras_en_movimiento": len(con)})
    (ses.salida / "resumen.json").write_text(json.dumps(res, indent=2))
    print(json.dumps(res["rc"], indent=2))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        col = lambda k: np.array([float(r[k]) if r[k] != "" else np.nan for r in filas])
        t = col("t")
        fig, ax = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
        ax[0].plot(t, col("rc_dir_pct"), label="RC"); ax[0].plot(t, col("sis_dir_pct"), label="sistema")
        ax[0].plot(t, col("fb_dir_pct"), ":", label="real (0x101)"); ax[0].set_ylabel("dirección %"); ax[0].legend()
        ax[1].plot(t, col("rc_acel_pct"), label="acel RC"); ax[1].plot(t, col("sis_acel_pct"), "--", label="acel sistema")
        ax[1].plot(t, col("rc_freno_pct"), label="freno RC"); ax[1].plot(t, col("sis_freno_pct"), "--", label="freno sistema")
        ax[1].set_ylabel("%"); ax[1].legend(fontsize=8)
        ax[2].plot(t, col("rc_a"), label="a RC (mapa inverso)"); ax[2].plot(t, col("sis_a"), label="a sistema")
        ax[2].set_ylabel("m/s²"); ax[2].set_xlabel("t [s]"); ax[2].legend()
        for x in ax:
            x.grid(alpha=.3)
        fig.tight_layout(); fig.savefig(ses.salida / "sombra_rc.png", dpi=110)
        print("Gráficas:", ses.salida / "sombra_rc.png")
    except Exception as e:
        print("Sin gráficas RC:", e)


def main():
    ap = argparse.ArgumentParser(description="Prueba en sombra con control remoto (no envía comandos)")
    ap.add_argument("--rc", choices=["can", "usb"], default=FUENTE_RC)
    ap.add_argument("--camara", choices=["udp", "virtual", "ninguna"], default=FUENTE_CAMARA)
    ap.add_argument("--lidar", choices=["velodyne_udp", "ros2_nube", "ros2_scan", "udp", "ninguno"],
                    default=FUENTE_LIDAR)
    ap.add_argument("--grafica", action="store_true", help="ventana con gráficas en vivo")
    ap.add_argument("--replay", help="raw.jsonl de una prueba anterior")
    ap.add_argument("--duracion", type=float, default=ps.DURACION_MAX)
    ap.add_argument("--salida", default=None)
    args = ap.parse_args()
    P = ps.construir_parametros()
    g = geometria_urdf()
    if g is not None:
        print(f"URDF: distancia entre ejes {g.wheelbase:.3f} m, radio de rueda {g.wheel_radius:.3f} m, "
              f"vías {g.track_front:.2f}/{g.track_rear:.2f} m")
        P.vehicle.wheelbase, P.encoder.wheel_radius = g.wheelbase, g.wheel_radius
    salida = Path(args.salida or Path(ps.CARPETA_SALIDA) / ("rc_" + datetime.now().strftime("%Y%m%d_%H%M%S")))
    salida.mkdir(parents=True, exist_ok=True)
    if args.replay:
        ses = correr_replay(P, args.replay, args, salida, mostrar=True)
    else:
        ses = correr_en_vivo(P, args, salida)
    reporte_rc(ses)


if __name__ == "__main__":
    main()
