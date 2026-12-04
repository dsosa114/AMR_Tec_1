#!/usr/bin/env python3
"""
PROGRAMA AUTÓNOMO CON ROS 2 — AMR TEC 1 (dos Jetson)
====================================================
Igual que correr_autonomo67.py (verificación previa, modos, paro suave, bitácoras, Feather
por serial), pero la cámara y el LiDAR llegan como TÓPICOS de ROS 2 desde
amr_perception/sensors_view.launch.py:

    JETSON B devel-ds@192.168.1.101           JETSON A traxxas@192.168.1.100  (maestra)
      VLP-16 driver  ── /velodyne_points ──┐    zed_wrapper (ZED 2i)
      robot_state_publisher (URDF) ─ /tf ──┤      ├─ /zed2i/zed_node/rgb/image_rect_color
                                           │      ├─ /zed2i/zed_node/depth/depth_registered
                                           │      └─ /zed2i/zed_node/odom  (odometría visual)
                                           └──> ESTE NODO (rclpy) ── serial ──> Feather v3.1
                                                  detector de color naranja (el básico del repo)
                                                  EKF + fusión + lattice de dos carriles + MPC (rebe)
                                                  publica /amr/estado, /amr/marcadores (RViz opcional)

El control NO usa ROS: ROS solo trae los sensores y publica el estado.
Requisitos: relojes sincronizados (chrony) — la fusión empareja cámara y LiDAR por tiempo.

UN SOLO COMANDO (en la Jetson A, con ROS y el workspace cargados):
    source /opt/ros/humble/setup.bash && source ~/Workspaces/amr_tec_1_ws/install/setup.bash
    python3 examples/nodo_autonomo67.py --modo sombra
    python3 examples/nodo_autonomo67.py --modo real --sin-watchdog-acepto
  Este programa lanza `ros2 launch amr_perception sensors_view.launch.py rviz:=false`
  (ZED aquí, LiDAR + URDF en la Jetson B por SSH, como siempre) y al salir lo detiene.
  Mientras el encoder no funcione:  --sin-encoder  (la velocidad sale de la odometría de la ZED)

  Alternativa con ros2 launch (sin teclado; órdenes por tópico, ver abajo):
    ros2 launch <rebe>/launch/autonomo67.launch.py modo:=sombra

OPCIONES PROPIAS
    --sin-lanzar-sensores   sensors_view ya está corriendo en otra terminal
    --rviz                  abre RViz: la vista de amr_description (modelo del auto amr.urdf.xacro, TF)
                            + launch/autonomo67.rviz (nube, clusters, detecciones, plan, imagen)
    --rviz-config RUTA      otra configuración base de RViz (por defecto: el .rviz de amr_description)
    --rviz-fixed FRAME      forzar el Fixed Frame (por defecto base_link si existe en el URDF)
    --urdf-en-b             el URDF corre en la Jetson B por SSH (por defecto corre en ESTA Jetson,
                            con su copia de amr_description, igual que display.launch.py)
    --ventana               ventana emergente (OpenCV) con la imagen de la ZED y las cajas detectadas
    --sensores-args "..."   argumentos extra para sensors_view.launch.py
    --sin-camara            solo LiDAR
    --marco-marcadores velodyne   frame de los marcadores (por defecto el del LiDAR)
  (más todas las de correr_autonomo67.py: --distancia, --duracion, --v-crucero, --monitor, ...)

ÓRDENES (teclado + Enter, o por tópico desde cualquier máquina de la red):
    p / parar      r / rearmar      q / salir      arrancar (confirmación del modo real)
    ros2 topic pub --once /amr/comando std_msgs/String "{data: parar}"

TÓPICOS QUE PUBLICA
    /amr/estado             std_msgs/String  JSON: estado, v, d, comandos, tasas, fallas, eventos (5 Hz)
    /amr/marcadores         MarkerArray: conos y obstáculos CONFIRMADOS (fusión) y el plan  (frame velodyne)
    /amr/lidar/clusters     MarkerArray: lo que ve el LiDAR en cada vuelta (verde)          (frame velodyne)
    /amr/camara/conos       MarkerArray: lo que ve la cámara, ya pasado al marco del LiDAR (amarillo)
    /amr/camara/imagen      sensor_msgs/Image: imagen de la ZED con las cajas y la distancia (5 Hz)
    Si los puntos amarillos (cámara) caen sobre los verdes (LiDAR), la posición de los sensores está bien.

SOLO VER LOS SENSORES (sin Feather, sin control, el auto no se mueve):
    python3 examples/nodo_autonomo67.py --modo ver --rviz          (o --ventana)
    Imprime cada segundo: Hz de LiDAR y cámara, clusters, conos detectados por la cámara,
    carril detectado (centro y ancho). Útil para ajustar HSV_MIN/HSV_MAX en jetson_vision_emisor.py.
"""
# =============================================================================
TOPICO_NUBE = "/velodyne_points"
TOPICO_IMAGEN = "/zed2i/zed_node/rgb/image_rect_color"
TOPICO_PROFUNDIDAD = "/zed2i/zed_node/depth/depth_registered"
TOPICO_INFO = "/zed2i/zed_node/rgb/camera_info"
TOPICO_ODOM = "/zed2i/zed_node/odom"
TOPICO_COMANDO = "/amr/comando"
TOPICO_ESTADO = "/amr/estado"
TOPICO_MARCADORES = "/amr/marcadores"
CAMARA_HZ = 10.0                  # detecciones por segundo (el detector corre en Python)
VO_HZ = 10.0
PUBLICAR_HZ = 5.0
ESPERA_SENSORES_S = 60.0          # la ZED y el SSH a la Jetson B tardan en arrancar
LATENCIA_MAX_S = 0.5

import json
import math
import os
import shlex
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI))
sys.path.insert(0, str(AQUI.parent))
import correr_autonomo67 as ca                                     # noqa: E402
import jetson_vision_emisor as jve                                 # noqa: E402  (detector básico de color)
from rebe.frenet import vehicle_local_pose                         # noqa: E402
from rebe.perception import CONE                                   # noqa: E402
from rebe.perception.velodyne import pointcloud2_to_xyz           # noqa: E402
from rebe.perception.zed import zed_pose_to_odometry              # noqa: E402

COMANDOS = {"parar": "p", "p": "p", "rearmar": "r", "r": "r", "salir": "q", "q": "q", "arrancar": "arrancar"}


# =============================================================================
# Conversión de mensajes (sin cv_bridge)
# =============================================================================
def sello(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def imagen_bgr(msg):
    enc = msg.encoding.lower()
    canales = {"bgra8": 4, "rgba8": 4, "bgr8": 3, "rgb8": 3}.get(enc)
    if canales is None:
        raise ValueError(f"codificación de imagen no soportada: {msg.encoding}")
    a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * canales]
    a = a.reshape(msg.height, msg.width, canales)
    if enc.startswith("rgb"):
        a = a[:, :, [2, 1, 0]]
    return np.ascontiguousarray(a[:, :, :3])


def imagen_profundidad(msg):
    enc = msg.encoding.upper()
    if enc == "32FC1":
        a = np.frombuffer(bytes(msg.data), np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
        return a.astype(float)
    if enc == "16UC1":                                 # milímetros
        a = np.frombuffer(bytes(msg.data), np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        return a.astype(float) / 1000.0
    raise ValueError(f"codificación de profundidad no soportada: {msg.encoding}")


def detecciones_camara(bgr, prof, fx, cx, prof_max=getattr(jve, "PROFUNDIDAD_MAX", 20.0)):
    """Cajas del detector de color -> [{bearing, label, confidence, range}] en el marco de la cámara
    (x adelante, y izquierda). La profundidad de la ZED es la distancia a lo largo del eje óptico."""
    cajas = jve.detectar_por_color(bgr)
    sy, sx = prof.shape[0] / bgr.shape[0], prof.shape[1] / bgr.shape[1]
    dets = []
    for i, c in enumerate(cajas):
        x1, y1, x2, y2 = c[:4]
        u = 0.5 * (x1 + x2)
        hw, hh = max(2, (x2 - x1) // 4), max(2, (y2 - y1) // 4)
        uc, vc = int(u * sx), int(0.5 * (y1 + y2) * sy)
        z = prof[max(vc - int(hh * sy), 0):vc + int(hh * sy) + 1, max(uc - int(hw * sx), 0):uc + int(hw * sx) + 1]
        z = z[np.isfinite(z) & (z > 0.2) & (z < prof_max)]
        if z.size < 3:
            continue
        zz = float(np.median(z))
        x, y = zz, -(u - cx) * zz / fx
        dets.append({"bearing": math.atan2(y, x), "label": c[4], "confidence": float(c[5]),
                     "range": math.hypot(x, y), "caja": i})
    return dets, cajas


def yaw_cuaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# =============================================================================
# Fuente ROS 2
# =============================================================================
# =============================================================================
# RViz: unir la vista de amr_description con la de este programa
# =============================================================================
def raiz_urdf(xml_txt, con_links=False):
    """Link raíz del URDF (el que no es hijo de ninguna articulación) [y el conjunto de links]."""
    import xml.etree.ElementTree as ET
    try:
        r = ET.fromstring(xml_txt)
    except ET.ParseError:
        return (None, set()) if con_links else None
    links = [l.get("name") for l in r.findall("link")]
    hijos = {j.find("child").get("link") for j in r.findall("joint") if j.find("child") is not None}
    raiz = [l for l in links if l not in hijos]
    raiz = raiz[0] if raiz else None
    return (raiz, set(links)) if con_links else raiz


def buscar_rviz_descripcion():
    """La configuración .rviz instalada con amr_description (si el paquete está en esta Jetson)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        d = Path(get_package_share_directory("amr_description"))
    except Exception:
        return None
    cands = [c for c in sorted(d.rglob("*.rviz")) if _leer_rviz(c) is not None]
    if not cands:
        return None
    pref = [c for c in cands if any(k in c.name.lower() for k in ("display", "amr", "urdf", "view"))]
    return (pref or cands)[0]


RVIZ_PROPIO = """Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: rviz_common/Views
    Name: Views
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Grid
      Enabled: true
      Name: Grid
      Cell Size: 1
      Plane Cell Count: 40
      Reference Frame: <Fixed Frame>
      Value: true
    - Class: rviz_default_plugins/PointCloud2
      Enabled: true
      Name: LiDAR (nube)
      Topic:
        Value: /velodyne_points
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Best Effort
      Style: Points
      Size (Pixels): 2
      Color Transformer: Intensity
      Value: true
    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: LiDAR clusters (verde)
      Topic:
        Value: /amr/lidar/clusters
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
      Value: true
    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: Camara conos (amarillo)
      Topic:
        Value: /amr/camara/conos
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
      Value: true
    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: Fusion y plan
      Topic:
        Value: /amr/marcadores
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
      Value: true
    - Class: rviz_default_plugins/Image
      Enabled: true
      Name: Camara (detecciones)
      Topic:
        Value: /amr/camara/imagen
        Depth: 2
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
      Value: true
  Enabled: true
  Global Options:
    Background Color: 40; 40; 40
    Fixed Frame: velodyne
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/Interact
    - Class: rviz_default_plugins/MoveCamera
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Name: Current View
      Scale: 25
      X: 8
      Y: 0
      Angle: 0
      Target Frame: <Fixed Frame>
      Value: TopDownOrtho (rviz_default_plugins)
Window Geometry:
  Height: 900
  Width: 1500
"""


def _display_robot():
    return {"Class": "rviz_default_plugins/RobotModel", "Enabled": True, "Name": "Auto (amr_description)",
            "Alpha": 0.8, "Description Source": "Topic", "Description File": "",
            "Description Topic": {"Value": "/robot_description", "Depth": 5,
                                  "Durability Policy": "Transient Local", "History Policy": "Keep Last",
                                  "Reliability Policy": "Reliable"},
            "TF Prefix": "", "Visual Enabled": True, "Collision Enabled": False, "Value": True}


def _display_tf():
    return {"Class": "rviz_default_plugins/TF", "Enabled": True, "Name": "TF", "Show Names": True,
            "Show Axes": True, "Show Arrows": False, "Marker Scale": 0.5, "Value": True}


def _leer_rviz(path):
    """Lee un .rviz (YAML). None si no existe o no es un .rviz válido (p. ej. otro archivo con ese nombre)."""
    import yaml
    try:
        d = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        return d if isinstance(d, dict) and "Visualization Manager" in d else None
    except Exception as e:
        print(f"aviso: {path} no es un .rviz válido ({str(e).splitlines()[0]}); se ignora")
        return None


def armar_config_rviz(base_path, propia_path, fixed=None, urdf_raiz=None, frame_nube="velodyne"):
    """Devuelve (config dict, de dónde salió la base)."""
    import yaml
    propia = _leer_rviz(propia_path) if Path(propia_path).is_file() else None
    if propia is None:
        propia = yaml.safe_load(RVIZ_PROPIO)              # copia interna de launch/autonomo67.rviz
    base_path = Path(base_path).expanduser() if base_path else buscar_rviz_descripcion()
    base = _leer_rviz(base_path) if base_path is not None and Path(base_path).is_file() else None
    if base is not None:
        cfg = base
        origen = str(base_path)
        vm = cfg.setdefault("Visualization Manager", {})
        disp = vm.setdefault("Displays", [])
        clases = {d.get("Class") for d in disp if isinstance(d, dict)}
        for d in propia["Visualization Manager"]["Displays"]:
            if d["Class"] == "rviz_default_plugins/Grid" and d["Class"] in clases:
                continue                                   # ya tiene su cuadrícula
            disp.append(d)
        if "rviz_default_plugins/RobotModel" not in clases:
            disp.insert(0, _display_robot())
        go = vm.setdefault("Global Options", {})
        if fixed:
            go["Fixed Frame"] = fixed
        elif not go.get("Fixed Frame"):
            go["Fixed Frame"] = urdf_raiz or frame_nube
        for d in disp:
            if isinstance(d, dict) and d.get("Class") == "rviz_default_plugins/RobotModel":
                # el URDF se publica UNA vez (latched): con Volatile, un RViz que abre después no lo recibe
                d["Description Source"] = "Topic"
                t = d.setdefault("Description Topic", {})
                if not isinstance(t, dict):
                    t = d["Description Topic"] = {"Value": "/robot_description"}
                t.setdefault("Value", "/robot_description")
                t["Durability Policy"] = "Transient Local"
                t.setdefault("Reliability Policy", "Reliable")
                t.setdefault("History Policy", "Keep Last")
                t.setdefault("Depth", 5)
                d["Enabled"] = True
    else:
        cfg = propia
        origen = "launch/autonomo67.rviz + modelo del auto (/robot_description)"
        disp = cfg["Visualization Manager"]["Displays"]
        disp.insert(1, _display_robot())
        disp.insert(2, _display_tf())
        cfg["Visualization Manager"]["Global Options"]["Fixed Frame"] = fixed or urdf_raiz or frame_nube
    return cfg, origen


def enviar_miniatura(sock, ip, bgr, cajas, ancho=320):
    """JPEG chico con las cajas detectadas para monitor_laptop.py (UDP 5011). Solo para ver."""
    try:
        import cv2
        h, w = bgr.shape[:2]
        k = ancho / float(w)
        vis = cv2.resize(bgr, (ancho, int(h * k)))
        for c in cajas:
            cv2.rectangle(vis, (int(c[0] * k), int(c[1] * k)), (int(c[2] * k), int(c[3] * k)), (0, 255, 0), 1)
        ok, jpg = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 60])
        if ok and len(jpg) < 60000:
            sock.sendto(jpg.tobytes(), (ip, 5011))
    except Exception:
        pass


class FuenteROS:
    nombre = "ros2"
    cabecera = __doc__.split("UN SOLO COMANDO")[0]

    def argumentos(self, ap):
        ap.add_argument("--sin-camara", action="store_true")
        ap.add_argument("--sin-lanzar-sensores", action="store_true")
        ap.add_argument("--rviz", action="store_true")
        ap.add_argument("--ventana", action="store_true")
        ap.add_argument("--rviz-config", default="",
                        help="RViz base (por defecto la de amr_description/rviz si existe)")
        ap.add_argument("--rviz-fixed", default="", help="forzar el Fixed Frame (por defecto base_link)")
        ap.add_argument("--urdf-en-b", action="store_true",
                        help="correr el URDF en la Jetson B como antes (por defecto corre en esta Jetson)")
        ap.add_argument("--sensores-args", default="")
        ap.add_argument("--marco-marcadores", default="auto",
                        help="frame de los marcadores; auto = el frame_id de /velodyne_points")

    # ------------------------------------------------------------ arranque
    def iniciar(self, args, P, hw, cola, teclas, t0, alto, salida):
        self.args, self.cola, self.teclas, self.t0, self.alto = args, cola, teclas, t0, alto
        self.lanzador = None
        self.lanzador_urdf = None
        if not args.sin_lanzar_sensores:
            cmd = ["ros2", "launch", "amr_perception", "sensors_view.launch.py",
                   "rviz:=false"] + shlex.split(args.sensores_args)
            self.urdf_local = not args.urdf_en_b and "description" not in args.sensores_args
            if self.urdf_local:
                # El URDF corre AQUÍ con la copia de amr_description de esta Jetson (la misma que
                # muestra `ros2 launch amr_description display.launch.py`). ros2 launch no acepta
                # "description_host:=" vacío, así que se apaga en sensors_view y se lanza aparte;
                # publish_lidar_tf:=false evita un segundo padre para el frame velodyne.
                cmd += ["use_description:=false", "publish_lidar_tf:=false"]
            if args.sin_camara:
                cmd.append("use_zed:=false")
            print("Lanzando sensores:", " ".join(cmd), f"(salida en {salida / 'sensores.log'})")
            self.log = open(salida / "sensores.log", "w")
            self.lanzador = subprocess.Popen(cmd, stdout=self.log, stderr=subprocess.STDOUT,
                                             stdin=subprocess.DEVNULL, start_new_session=True)
            if self.urdf_local:
                cmd_u = ["ros2", "launch", "amr_description", "display.launch.py", "rviz:=false"]
                print("Lanzando URDF aquí:", " ".join(cmd_u), f"(salida en {salida / 'urdf.log'})")
                self.lanzador_urdf = subprocess.Popen(cmd_u, stdout=open(salida / "urdf.log", "w"),
                                                      stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                                      start_new_session=True)
        self.rviz = None
        self.salida = salida
        self.frame_nube = None
        if args.rviz:
            threading.Thread(target=self._abrir_rviz, daemon=True, name="rviz").start()
        if self.lanzador is not None:
            self._vigilar(self.lanzador, salida / "sensores.log", "sensors_view")
        if self.lanzador_urdf is not None:
            self._vigilar(self.lanzador_urdf, salida / "urdf.log", "amr_description (URDF)")
        try:
            import rclpy
        except ImportError:
            sys.exit("No se encontró rclpy: haga `source /opt/ros/humble/setup.bash` "
                     "y el setup.bash de su workspace antes de correr.")
        from rclpy.executors import SingleThreadedExecutor
        rclpy.init()
        self.rclpy = rclpy
        self.nodo = self._crear_nodo(P)
        self.ejecutor = SingleThreadedExecutor()
        self.ejecutor.add_node(self.nodo)
        threading.Thread(target=self._girar, daemon=True, name="ros-spin").start()
        threading.Thread(target=self._trabajo_lidar, daemon=True, name="lidar").start()
        if not args.sin_camara:
            threading.Thread(target=self._trabajo_camara, daemon=True, name="camara").start()
        self.P = P
        self._t_pub = 0.0

    def _crear_nodo(self, P):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import CameraInfo, Image, PointCloud2
        from std_msgs.msg import String
        from visualization_msgs.msg import MarkerArray

        nodo = Node("amr_autonomo67")
        self.filtro = ca.psrc.filtro_nube(P)
        self.ultimo = {"nube": None, "img": None, "prof": None}
        self.ev_nube, self.ev_img = threading.Event(), threading.Event()
        self.fx = self.cx = None
        self.vo_prev = None
        self._t_vo = 0.0
        self.mini = None
        if self.args.monitor:
            import socket
            self.mini = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        def cb_nube(m):
            self.ultimo["nube"] = m
            self.ev_nube.set()

        def cb_img(m):
            self.ultimo["img"] = m
            self.ev_img.set()

        def cb_prof(m):
            self.ultimo["prof"] = m

        def cb_info(m):
            self.fx, self.cx = float(m.k[0]), float(m.k[2])

        def cb_odom(m):
            p = m.pose.pose
            act = (p.position.x, p.position.y, yaw_cuaternion(p.orientation), sello(m))
            if self.vo_prev is not None and act[3] - self.vo_prev[3] >= 1.0 / VO_HZ:
                r = zed_pose_to_odometry(self.vo_prev, act)
                if r is not None:
                    self.cola.put((self._t(), "vo", {"v": round(r[0], 4), "w": round(r[1], 5),
                                                     "latency": self._latencia(act[3])}))
                self.vo_prev = act
            elif self.vo_prev is None:
                self.vo_prev = act

        def cb_cmd(m):
            k = COMANDOS.get(m.data.strip().lower())
            if k:
                print(f"\n>> orden por tópico: {m.data}")
                self.teclas.put(k)

        q = qos_profile_sensor_data
        nodo.create_subscription(PointCloud2, TOPICO_NUBE, cb_nube, q)
        if not self.args.sin_camara:
            nodo.create_subscription(Image, TOPICO_IMAGEN, cb_img, q)
            nodo.create_subscription(Image, TOPICO_PROFUNDIDAD, cb_prof, q)
            nodo.create_subscription(CameraInfo, TOPICO_INFO, cb_info, q)
        nodo.create_subscription(Odometry, TOPICO_ODOM, cb_odom, q)
        nodo.create_subscription(String, TOPICO_COMANDO, cb_cmd, 10)
        self.urdf_raiz = None
        self.urdf_links = set()

        def cb_urdf(m):
            raiz, links = raiz_urdf(m.data, con_links=True)
            if raiz and raiz != self.urdf_raiz:
                self.urdf_raiz, self.urdf_links = raiz, links
                print(f"URDF recibido: {len(links)} links, raíz = {raiz}, "
                      f"base_link {'sí' if 'base_link' in links else 'NO'}, "
                      f"base_footprint {'sí' if 'base_footprint' in links else 'NO'}")
        from rclpy.qos import DurabilityPolicy, QoSProfile
        nodo.create_subscription(String, "/robot_description", cb_urdf,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_estado = nodo.create_publisher(String, TOPICO_ESTADO, 10)
        self.pub_marc = nodo.create_publisher(MarkerArray, TOPICO_MARCADORES, 10)
        self.pub_clusters = nodo.create_publisher(MarkerArray, "/amr/lidar/clusters", 10)
        self.pub_cam_conos = nodo.create_publisher(MarkerArray, "/amr/camara/conos", 10)
        self.pub_img = nodo.create_publisher(Image, "/amr/camara/imagen", 2)
        self.ult_dets, self.ult_cajas, self.ult_clusters = [], [], []
        self._t_img = 0.0
        return nodo

    def _vigilar(self, proc, log_path, nombre):
        """Si un lanzador termina solo (error), muestra el final de su log en la terminal."""
        def bucle():
            while not self.alto.is_set():
                if proc.poll() is not None:
                    time.sleep(0.5)
                    try:
                        cola = Path(log_path).read_text(errors="ignore").splitlines()[-15:]
                    except Exception:
                        cola = []
                    print(f"\n!! {nombre} terminó (código {proc.returncode}). Últimas líneas de {log_path}:")
                    for ln in cola:
                        print("   ", ln)
                    return
                time.sleep(1.0)
        threading.Thread(target=bucle, daemon=True).start()

    @property
    def marco(self):
        m = self.args.marco_marcadores
        return (self.frame_nube or "velodyne") if m == "auto" else m

    def _abrir_rviz(self):
        """
        Abre RViz cuando llega la primera nube. La vista se arma uniendo:
          1) la configuración de RViz de amr_description (o --rviz-config), con su Fixed Frame
             (normalmente el link raíz del URDF amr.urdf.xacro) y su modelo del auto;
          2) las vistas de este programa (launch/autonomo67.rviz): nube, clusters, conos de la
             cámara, fusión, plan e imagen anotada.
        Si no hay configuración de amr_description, agrega el RobotModel (/robot_description)
        y usa como Fixed Frame el link raíz del URDF; sin URDF, el frame de la nube.
        Sin un Fixed Frame que exista, RViz se queda en gris sin dibujar nada.
        """
        t_lim = time.monotonic() + 30.0
        while (self.frame_nube is None or (self.urdf_raiz is None and time.monotonic() < t_lim - 10.0)) \
                and time.monotonic() < t_lim and not self.alto.is_set():
            time.sleep(0.2)
        if self.urdf_raiz is None:
            print("aviso: no llegó /robot_description: RViz se abre sin el modelo del auto")
        fijo = self.args.rviz_fixed or ("base_link" if "base_link" in self.urdf_links else None)
        try:
            cfg, origen = armar_config_rviz(self.args.rviz_config, AQUI.parent / "launch" / "autonomo67.rviz",
                                            fijo, self.urdf_raiz, self.marco)
        except Exception as e:
            print("aviso: no se pudo armar la configuración de RViz:", e)
            cfg, origen = None, "ninguna"
        args = []
        if cfg is not None:
            tmp = self.salida / "autonomo67_completo.rviz"
            import yaml
            tmp.write_text(yaml.safe_dump(cfg, sort_keys=False, allow_unicode=True), encoding="utf-8")
            args = ["-d", str(tmp)]
            fijo = cfg["Visualization Manager"]["Global Options"].get("Fixed Frame")
            print(f"Abriendo RViz: base = {origen}, Fixed Frame = {fijo}  (config en {tmp})")
        try:
            self.rviz = subprocess.Popen(["rviz2"] + args, stdout=open(self.salida / "rviz.log", "w"),
                                         stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
        except FileNotFoundError:
            print("No se encontró rviz2 (¿source /opt/ros/humble/setup.bash?)")

    def _girar(self):
        while not self.alto.is_set() and self.rclpy.ok():
            self.ejecutor.spin_once(timeout_sec=0.1)

    def _t(self):
        return time.monotonic() - self.t0

    def _latencia(self, stamp):
        ahora = self.nodo.get_clock().now().nanoseconds * 1e-9
        return float(min(max(ahora - stamp, 0.0), LATENCIA_MAX_S))

    # ------------------------------------------------------------ trabajadores
    def _trabajo_lidar(self):
        while not self.alto.is_set():
            if not self.ev_nube.wait(0.2):
                continue
            self.ev_nube.clear()
            m = self.ultimo["nube"]
            if self.frame_nube is None:
                self.frame_nube = getattr(m.header, "frame_id", "") or "velodyne"
                print(f"LiDAR: primera nube recibida (frame_id = {self.frame_nube})")
            try:
                cl = self.filtro(pointcloud2_to_xyz(m))
                self.cola.put((self._t(), "lidar", {"lidar": cl, "latency": self._latencia(sello(m))}))
                self.ult_clusters = cl
                self._publicar_clusters(cl)
            except Exception as e:
                self.cola.put((self._t(), "error", f"nube del LiDAR: {e}"))
                time.sleep(1.0)

    def _trabajo_camara(self):
        k, t_ult = 0, 0.0
        while not self.alto.is_set():
            if not self.ev_img.wait(0.2):
                continue
            self.ev_img.clear()
            if time.monotonic() - t_ult < 1.0 / CAMARA_HZ:
                continue
            mi, mp = self.ultimo["img"], self.ultimo["prof"]
            if mi is None or mp is None or self.fx is None or abs(sello(mi) - sello(mp)) > 0.1:
                continue
            t_ult = time.monotonic()
            try:
                bgr, prof = imagen_bgr(mi), imagen_profundidad(mp)
                dets, cajas = detecciones_camara(bgr, prof, self.fx, self.cx)
            except Exception as e:
                self.cola.put((self._t(), "error", f"cámara: {e}"))
                time.sleep(1.0)
                continue
            self.cola.put((self._t(), "camara", {"camera": dets, "latency": self._latencia(sello(mi)),
                                                 "seq": k, "src": "ros"}))
            k += 1
            self.ult_dets, self.ult_cajas = dets, cajas
            self._publicar_camara(bgr, cajas, dets)
            if self.mini is not None and k % 5 == 0:                     # ~2 Hz
                enviar_miniatura(self.mini, self.args.monitor, bgr, cajas)

    # ------------------------------------------------------------ vista de los sensores
    def _marker(self, i, tipo, rgba, escala, ns="amr"):
        from visualization_msgs.msg import Marker
        mk = Marker()
        mk.header.frame_id = self.marco
        mk.header.stamp = self.nodo.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = ns, i, tipo, Marker.ADD
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = escala
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = rgba
        return mk

    def _publicar_clusters(self, cl):
        try:
            from geometry_msgs.msg import Point
            from visualization_msgs.msg import Marker, MarkerArray
            mk = self._marker(0, Marker.SPHERE_LIST, (0.1, 1.0, 0.2, 0.9), 0.3, "lidar")
            for c in cl:
                mk.points.append(Point(x=float(c["x"]), y=float(c["y"]), z=0.0))
            self.pub_clusters.publish(MarkerArray(markers=[mk]))
        except Exception:
            pass

    def _publicar_camara(self, bgr, cajas, dets):
        """Detecciones de la cámara en el marco del LiDAR (deben caer sobre los clusters) e imagen anotada."""
        try:
            from geometry_msgs.msg import Point
            from visualization_msgs.msg import Marker, MarkerArray
            cam, lid, _ = ca.psrc.extrinsecos()
            mk = self._marker(0, Marker.SPHERE_LIST, (1.0, 0.9, 0.0, 1.0), 0.25, "camara")
            cc, sc = math.cos(cam.yaw), math.sin(cam.yaw)
            cl, sl = math.cos(lid.yaw), math.sin(lid.yaw)
            for d in dets:
                xc, yc = d["range"] * math.cos(d["bearing"]), d["range"] * math.sin(d["bearing"])
                bx, by = cam.x + cc * xc - sc * yc, cam.y + sc * xc + cc * yc          # marco del auto
                bx, by = bx - lid.x, by - lid.y
                mk.points.append(Point(x=float(cl * bx + sl * by), y=float(-sl * bx + cl * by), z=0.3))
            self.pub_cam_conos.publish(MarkerArray(markers=[mk]))
        except Exception:
            pass
        if time.monotonic() - self._t_img < 0.2 and not self.args.ventana:
            return
        self._t_img = time.monotonic()
        try:
            import cv2
            vis = bgr.copy()
            dist = {d["caja"]: d["range"] for d in dets}
            for i, c in enumerate(cajas):
                ok = i in dist
                col = (0, 255, 0) if ok else (0, 0, 255)          # rojo = sin profundidad válida
                cv2.rectangle(vis, (int(c[0]), int(c[1])), (int(c[2]), int(c[3])), col, 2)
                cv2.putText(vis, f"{dist[i]:.1f} m" if ok else "sin prof.", (int(c[0]), max(int(c[1]) - 6, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
            cv2.putText(vis, f"{len(cajas)} cajas naranjas, {len(dets)} con profundidad", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            esc = 640.0 / vis.shape[1]
            vis = cv2.resize(vis, (640, int(vis.shape[0] * esc)))
            if self.args.ventana:
                cv2.imshow("AMR - camara (Esc no cierra el programa)", vis)
                cv2.waitKey(1)
            from sensor_msgs.msg import Image
            im = Image()
            im.header.stamp = self.nodo.get_clock().now().to_msg()
            im.header.frame_id = "zed2i_left_camera_frame"
            im.height, im.width = vis.shape[:2]
            im.encoding, im.is_bigendian, im.step = "bgr8", 0, vis.shape[1] * 3
            im.data = vis.tobytes()
            self.pub_img.publish(im)
        except Exception as e:
            if not getattr(self, "_aviso_img", False):
                print("aviso: imagen anotada:", e)
                self._aviso_img = True

    # ------------------------------------------------------------ verificación / salida
    def espera_verificacion(self, args):
        return ESPERA_SENSORES_S

    def listo(self, ses, ahora):
        ok = ses.tasa("lidar", ahora) >= 5
        if not self.args.sin_camara:
            ok = ok and ses.tasa("camara", ahora) >= 3
        if not ses.usar_encoder:
            ok = ok and ses.tasa("vo", ahora) >= 3
        return ok

    def publicar(self, ses, st, ahora, extra):
        if ahora - self._t_pub < 1.0 / PUBLICAR_HZ:
            return
        self._t_pub = ahora
        try:
            self._publicar_estado(ses, st, ahora, extra)
            self._publicar_marcadores(ses)
        except Exception as e:                              # nunca detener el control por la vista
            if not getattr(self, "_aviso_pub", False):
                print("aviso: no se pudo publicar en ROS:", e)
                self._aviso_pub = True

    def _publicar_estado(self, ses, st, ahora, extra):
        from std_msgs.msg import String
        m = ses.m
        c = st.cmd if st is not None else None
        d = {"t": round(ahora, 2), "modo": ses.modo, "estado": st.state if st else "VERIFICANDO",
             "mpc": st.mpc_status if st else "", "v": round(float(m.ekf.x[3]), 2), "d": round(float(m.ekf.x[1]), 2),
             "d_f": None if m.plan is None else round(float(m.plan.d_f), 2), "odometro": round(ses.odometro, 1),
             "cmd": None if c is None else [c.steer_pct, c.brake_pct, c.throttle_pct],
             "tasas": {k: round(ses.tasa(k, ahora), 1) for k in ses.tasas},
             "falla": getattr(ses.hw, "fault", None), "eventos": [str(e[1]) for e in m.events[-6:]], **extra}
        self.pub_estado.publish(String(data=json.dumps(d, default=str)))

    def _publicar_marcadores(self, ses):
        """Conos, obstáculos y plan en el marco del LiDAR (se ven encima de la nube en RViz)."""
        from geometry_msgs.msg import Point
        from visualization_msgs.msg import Marker, MarkerArray
        m = ses.m
        cam, lid, _ = ca.psrc.extrinsecos()
        xl, yl, pl = vehicle_local_pose(m.ekf.x, m.path)
        cp, sp = math.cos(pl), math.sin(pl)
        cl, sl = math.cos(lid.yaw), math.sin(lid.yaw)

        def local_a_lidar(x, y):
            dx, dy = x - xl, y - yl
            bx, by = cp * dx + sp * dy, -sp * dx + cp * dy               # marco del auto (eje trasero)
            bx, by = bx - lid.x, by - lid.y
            return cl * bx + sl * by, -sl * bx + cl * by

        marcador = self._marker
        conos = marcador(0, Marker.SPHERE_LIST, (1.0, 0.5, 0.0, 1.0), 0.35)
        obst = marcador(1, Marker.CUBE_LIST, (1.0, 0.0, 0.0, 0.9), 0.6)
        for o in m.objects.confirmed():
            x, y = local_a_lidar(o.x, o.y)
            (conos if o.kind == CONE else obst).points.append(Point(x=float(x), y=float(y), z=-0.5))
        plan = marcador(2, Marker.LINE_STRIP, (0.1, 0.4, 1.0, 1.0), 0.12)
        if m.plan is not None:
            xs, ys, _ = m.path.to_local(m.plan.s[::3], m.plan.d[::3])
            for x, y in zip(np.atleast_1d(xs), np.atleast_1d(ys)):
                px, py = local_a_lidar(float(x), float(y))
                plan.points.append(Point(x=float(px), y=float(py), z=-0.6))
        self.pub_marc.publish(MarkerArray(markers=[conos, obst, plan]))

    def detener(self):
        if self.rviz is not None and self.rviz.poll() is None:
            self.rviz.terminate()
        if self.args.ventana:
            try:
                import cv2
                cv2.destroyAllWindows()
            except Exception:
                pass
        try:
            self.ejecutor.shutdown(timeout_sec=1.0)
            self.nodo.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass
        if self.lanzador_urdf is not None and self.lanzador_urdf.poll() is None:
            try:
                os.killpg(self.lanzador_urdf.pid, signal.SIGINT)
                self.lanzador_urdf.wait(timeout=5)
            except Exception:
                pass
        if self.lanzador is not None and self.lanzador.poll() is None:
            print("Deteniendo sensors_view (ZED y, por SSH, la Jetson B) ...")
            try:
                os.killpg(self.lanzador.pid, signal.SIGINT)    # como Ctrl+C: también corta el SSH
                self.lanzador.wait(timeout=10)
            except Exception:
                try:
                    os.killpg(self.lanzador.pid, signal.SIGTERM)
                except Exception:
                    pass


# =============================================================================
# --modo ver: solo sensores y visualización (sin Feather ni control)
# =============================================================================
class HardwareNulo(ca.HardwareInterface):
    fault = None

    def open(self):
        pass

    def send(self, cmd):
        pass

    def emergency_stop(self):
        pass

    def close(self):
        pass

    def read_feedback(self):
        return {"t_feather_ms": None, "age_s": None, "mode": None, "steer_meas_pct": None,
                "brake_meas_pct": None, "applied": {}, "fault": None, "raw": None}


def ver_main():
    import argparse
    import queue
    from datetime import datetime
    ap = argparse.ArgumentParser(description="AMR TEC 1 — ver cámara y LiDAR por ROS 2 (sin mover el auto)")
    ap.add_argument("--modo", choices=["ver"], required=True)
    ap.add_argument("--monitor", default="")
    ap.add_argument("--duracion", type=float, default=3600.0)
    fuente = FuenteROS()
    fuente.argumentos(ap)
    args = ap.parse_args()
    P = ca.ps.construir_parametros()
    hw = HardwareNulo()
    master = ca.MasterReal(P, hw, require_lane_fit=True)
    salida = Path(ca.CARPETA_SALIDA) / f"{datetime.now():%Y%m%d_%H%M%S}_ver"
    ses = ca.Sesion(P, master, hw, salida, "ver", not args.sin_camara)
    ses.usar_encoder = False
    cola, teclas, alto, t0 = queue.Queue(), queue.Queue(), threading.Event(), time.monotonic()
    print(__doc__.split("UN SOLO COMANDO")[0])
    print("MODO VER: el auto NO se controla (no se abre el Feather). q+Enter o Ctrl+C para salir.\n")
    fuente.iniciar(args, P, hw, cola, teclas, t0, alto, salida)
    threading.Thread(target=ca.hilo_teclado, args=(teclas, alto), daemon=True).start()
    t_pant = 0.0
    try:
        while time.monotonic() - t0 < args.duracion:
            ahora = time.monotonic() - t0
            while True:
                try:
                    t, src, datos = cola.get_nowait()
                except queue.Empty:
                    break
                if src == "error":
                    print("ERROR:", datos)
                else:
                    ses.evento(t, src, datos)
            master.ekf.predict_to(max(ahora, master.ekf.t))
            fuente.publicar(ses, None, ahora, {"ver": True})
            try:
                if teclas.get_nowait() == "q":
                    break
            except queue.Empty:
                pass
            if ahora - t_pant >= 1.0:
                t_pant = ahora
                fit = master.last_lane_fit
                carril = (f"centro {fit.center_offset:+.2f} m" + (f", ancho {fit.width:.1f} m" if fit.width else
                                                                    " (una orilla)")) \
                    if fit is not None and fit.valid else "no detectado"
                lo, hi = master.fusion.p.cone_extent
                conos_l = sum(1 for c in fuente.ult_clusters if lo <= c["extent"] <= hi)
                dist = sorted(round(d["range"], 1) for d in fuente.ult_dets)[:6]
                print(f"t={ahora:6.1f}s | LiDAR {ses.tasa('lidar', ahora):4.1f} Hz, {len(fuente.ult_clusters):3d} clusters"
                      f" ({conos_l} tamaño cono) | cámara {ses.tasa('camara', ahora):4.1f} Hz, "
                      f"{len(fuente.ult_cajas)} cajas, {len(fuente.ult_dets)} con prof. {dist} | "
                      f"VO {ses.tasa('vo', ahora):4.1f} Hz v={ses.v_vo:+.2f} | carril {carril} | "
                      f"confirmados {len(master.objects.confirmed())}")
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        alto.set()
        fuente.detener()
        ses.cerrar({"modo": "ver"})
        print(f"Bitácora (raw.jsonl con cámara/LiDAR) en {salida}")


if __name__ == "__main__":
    if "ver" in sys.argv[sys.argv.index("--modo") + 1:sys.argv.index("--modo") + 2] if "--modo" in sys.argv else False:
        ver_main()
    else:
        ca.main(fuente=FuenteROS(), modos=("sombra", "real"), monitor_defecto="")