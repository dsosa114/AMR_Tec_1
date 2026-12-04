# Un solo comando con ros2 launch (Jetson A, la maestra):
#   ros2 launch <ruta_a_rebe>/launch/autonomo67.launch.py modo:=sombra
#   ros2 launch <ruta_a_rebe>/launch/autonomo67.launch.py modo:=real extra:="--sin-watchdog-acepto --distancia 15"
#
# Incluye amr_perception/sensors_view.launch.py SIN modificarlo (ZED aquí; LiDAR + URDF en la
# Jetson B por SSH) y corre examples/nodo_autonomo67.py con --sin-lanzar-sensores.
#
# Con ros2 launch el programa NO lee el teclado: las órdenes van por tópico, desde aquí o la laptop:
#   ros2 topic pub --once /amr/comando std_msgs/String "{data: arrancar}"   (confirmar el modo real)
#   ros2 topic pub --once /amr/comando std_msgs/String "{data: parar}"      (paro suave y termina)
#   ros2 topic pub --once /amr/comando std_msgs/String "{data: rearmar}"
#   ros2 topic pub --once /amr/comando std_msgs/String "{data: salir}"      (paro de emergencia)
# Ctrl+C en esta terminal = paro de emergencia y se detiene todo.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

NODO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "examples", "nodo_autonomo67.py")


def setup(context):
    v = lambda n: LaunchConfiguration(n).perform(context)
    sensores = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("amr_perception"),
                                                   "launch", "sensors_view.launch.py")),
        launch_arguments={"rviz": v("rviz")}.items())
    cmd = ["python3", "-u", os.path.normpath(NODO), "--modo", v("modo"), "--sin-lanzar-sensores"]
    cmd += v("extra").split()
    return [sensores, ExecuteProcess(cmd=cmd, name="amr_autonomo67", output="screen", emulate_tty=True,
                                     cwd=os.path.expanduser(v("carpeta_bitacoras")))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("modo", default_value="sombra", description="sombra | real"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("extra", default_value="", description='p. ej. "--sin-encoder --distancia 15"'),
        DeclareLaunchArgument("carpeta_bitacoras", default_value="~",
                              description="aquí se crea autonomo_logs/"),
        OpaqueFunction(function=setup),
    ])