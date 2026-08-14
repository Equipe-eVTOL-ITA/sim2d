"""
O no que se faz passar pelo PX4.

A MISSAO NAO SABE QUE ESTA NUM SIMULADOR. Ela fala com a classe `Drone` como
sempre; a `Drone` fala com o que ela acredita ser o PX4; e o que responde e este
no. O binario da fase roda sem uma linha de diferenca -- o mesmo que vai para o
Gazebo e para o drone.

E a mesma razao pela qual a `vision_geometry` foi extraida do no ROS: testar o
programa que vai voar, e nao uma copia dele que pode divergir.

O CONTRATO, tirado do drone_lib e nao suposto:

  recebe   /fmu/in/trajectory_setpoint    position[3] em NED, yaw
           /fmu/in/vehicle_command        armar, desarmar, modo offboard

  publica  /fmu/out/vehicle_odometry      position, velocity, q  (o que a
                                          missao ACHA que sabe -- pode derivar)
           /fmu/out/vehicle_status        arming_state, nav_state
           /fmu/out/timesync_status       a Drone o usa para datar a odometria
           /scan                          sensor_msgs/LaserScan

QoS best_effort e volatile, que e o que o micro-XRCE-DDS do PX4 usa. Um QoS
incompativel aqui faria os topicos existirem sem nunca casar -- e o sintoma
seria a missao esperando odometria para sempre, sem erro nenhum.
"""

from __future__ import annotations

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (
    TimesyncStatus,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
)
from sensor_msgs.msg import LaserScan

from .mapa import carregar
from .mundo import Config, Mundo, Pose

_DT = 0.02  # 50 Hz de fisica


def _qos_px4() -> QoSProfile:
    q = QoSProfile(depth=5)
    q.reliability = ReliabilityPolicy.BEST_EFFORT
    q.durability = DurabilityPolicy.VOLATILE
    return q


class Sim2D(Node):

    def __init__(self):
        super().__init__("sim2d")

        self.declare_parameter("mapa", "")
        self.declare_parameter("inicio_x", 0.0)
        self.declare_parameter("inicio_y", 0.0)
        self.declare_parameter("inicio_yaw", 0.0)

        self.declare_parameter("vel_max", 0.6)
        self.declare_parameter("vel_yaw_max", 1.0)
        self.declare_parameter("raio_drone", 0.20)

        self.declare_parameter("lidar_n_raios", 360)
        self.declare_parameter("lidar_alcance", 8.0)
        self.declare_parameter("lidar_ruido", 0.01)

        # A odometria pode mentir, e e isso que faz o teste valer. Ver mundo.py.
        self.declare_parameter("deriva_por_metro", 0.0)
        self.declare_parameter("deriva_yaw_por_rad", 0.0)
        self.declare_parameter("ruido_odom", 0.0)
        self.declare_parameter("semente", -1)

        self.declare_parameter("grafico", True)
        self.declare_parameter("scan_topic", "/scan")

        # Onde a missao precisa chegar, e onde escrever o veredito. Sao os dois
        # parametros que o modo lote usa; fora dele ficam vazios e o simulador
        # nao julga nada.
        self.declare_parameter("alvo_x", float("nan"))
        self.declare_parameter("alvo_y", float("nan"))
        self.declare_parameter("alvo_raio", 0.30)
        self.declare_parameter("resultado_json", "")

        caminho = self.get_parameter("mapa").value
        if not caminho:
            raise ValueError(
                "o parametro 'mapa' e obrigatorio: caminho do YAML da planta.")

        semente = int(self.get_parameter("semente").value)
        alvo_x = float(self.get_parameter("alvo_x").value)
        alvo_y = float(self.get_parameter("alvo_y").value)
        config = Config(
            vel_max=float(self.get_parameter("vel_max").value),
            vel_yaw_max=float(self.get_parameter("vel_yaw_max").value),
            raio_drone=float(self.get_parameter("raio_drone").value),
            lidar_n_raios=int(self.get_parameter("lidar_n_raios").value),
            lidar_alcance=float(self.get_parameter("lidar_alcance").value),
            lidar_ruido=float(self.get_parameter("lidar_ruido").value),
            deriva_por_metro=float(self.get_parameter("deriva_por_metro").value),
            deriva_yaw_por_rad=float(self.get_parameter("deriva_yaw_por_rad").value),
            ruido_odom=float(self.get_parameter("ruido_odom").value),
            alvo_x=None if math.isnan(alvo_x) else alvo_x,
            alvo_y=None if math.isnan(alvo_y) else alvo_y,
            alvo_raio=float(self.get_parameter("alvo_raio").value),
            semente=None if semente < 0 else semente,
        )

        mapa = carregar(caminho)
        inicio = Pose(
            float(self.get_parameter("inicio_x").value),
            float(self.get_parameter("inicio_y").value),
            0.0,
            float(self.get_parameter("inicio_yaw").value),
        )
        self.mundo = Mundo(mapa, config, inicio)

        qos = _qos_px4()
        self.pub_odom = self.create_publisher(
            VehicleOdometry, "/fmu/out/vehicle_odometry", qos)
        self.pub_status = self.create_publisher(
            VehicleStatus, "/fmu/out/vehicle_status", qos)
        self.pub_timesync = self.create_publisher(
            TimesyncStatus, "/fmu/out/timesync_status", qos)
        self.pub_scan = self.create_publisher(
            LaserScan, str(self.get_parameter("scan_topic").value), 10)

        self.create_subscription(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", self._setpoint, qos)
        self.create_subscription(
            VehicleCommand, "/fmu/in/vehicle_command", self._comando, qos)

        self.create_timer(_DT, self._passo)
        self.create_timer(0.1, self._publicar_scan)
        self.create_timer(0.2, self._publicar_status)

        self.vista = None
        if bool(self.get_parameter("grafico").value):
            from .vista import Vista
            self.vista = Vista(self.mundo)
            self.create_timer(0.05, self.vista.desenhar)

        self._veredito: str | None = None
        self._resultado_json = str(self.get_parameter("resultado_json").value)
        self.get_logger().info(
            f"sim2d com '{caminho}': {len(mapa.comodos)} comodos, "
            f"deriva {config.deriva_por_metro} m/m, semente {config.semente}")

    # ── Entradas ────────────────────────────────────────────────────────────

    def _setpoint(self, msg: TrajectorySetpoint) -> None:
        if any(math.isnan(v) for v in msg.position[:3]):
            return
        yaw = None if math.isnan(msg.yaw) else float(msg.yaw)
        self.mundo.comandar(
            float(msg.position[0]), float(msg.position[1]),
            float(msg.position[2]), yaw)

    def _comando(self, msg: VehicleCommand) -> None:
        if msg.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            armar = msg.param1 > 0.5
            if armar != self.mundo.armado:
                self.get_logger().info("armado" if armar else "desarmado")
            self.mundo.armado = armar

    # ── Saidas ──────────────────────────────────────────────────────────────

    def _agora_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def _passo(self) -> None:
        self.mundo.passo(_DT)
        self._checar_veredito()

        self._publicar_odometria()

    def _checar_veredito(self) -> None:
        """
        Registra o desfecho uma unica vez e, no modo lote, encerra.

        Encerrar sozinho e o que faz o lote ser rapido: sem isto, cada execucao
        esperaria o timeout inteiro mesmo tendo batido no primeiro segundo, e
        cinquenta execucoes levariam minutos em vez de segundos.
        """
        r = self.mundo.resultado
        if r == "andando" or self._veredito is not None:
            return

        self._veredito = r
        c = self.mundo.comodo_atual()
        onde = (f"({self.mundo.verdade.x:.2f}, {self.mundo.verdade.y:.2f}) "
                f"em '{c.nome if c else 'fora da planta'}'")
        if r == "colisao":
            self.get_logger().error(f"COLIDIU {onde}")
        else:
            self.get_logger().info(f"CHEGOU {onde}")

        self._gravar_resultado(r)
        if self._resultado_json:
            raise SystemExit(0)

    def _gravar_resultado(self, veredito: str) -> None:
        if not self._resultado_json:
            return
        m = self.mundo
        c = m.comodo_atual()
        with open(self._resultado_json, "w", encoding="utf-8") as f:
            json.dump({
                "veredito": veredito,
                "x": m.verdade.x, "y": m.verdade.y, "yaw": m.verdade.yaw,
                "comodo": c.nome if c else None,
                "erro_de_localizacao": m.erro_de_localizacao,
                "distancia_percorrida": m.distancia_percorrida,
            }, f)

    def _publicar_odometria(self) -> None:
        e = self.mundo.estimada
        msg = VehicleOdometry()
        msg.timestamp = msg.timestamp_sample = self._agora_us()
        msg.pose_frame = VehicleOdometry.POSE_FRAME_NED
        msg.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
        msg.position = [float(e.x), float(e.y), float(e.z)]
        msg.velocity = [0.0, 0.0, 0.0]

        # Quaternion de guinada pura, em wxyz -- a ordem do PX4, que NAO e a do
        # tf2. A Drone reordena ao ler; publicar em xyzw daria uma atitude
        # plausivel e errada.
        meio = e.yaw / 2.0
        msg.q = [float(math.cos(meio)), 0.0, 0.0, float(math.sin(meio))]
        self.pub_odom.publish(msg)

        ts = TimesyncStatus()
        ts.timestamp = msg.timestamp
        self.pub_timesync.publish(ts)

    def _publicar_status(self) -> None:
        s = VehicleStatus()
        s.timestamp = self._agora_us()
        s.arming_state = (VehicleStatus.ARMING_STATE_ARMED if self.mundo.armado
                          else VehicleStatus.ARMING_STATE_DISARMED)
        # Sempre OFFBOARD: o simulador nao modela troca de modo, e a missao so
        # precisa que o modo nao a impeca de comandar.
        s.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        self.pub_status.publish(s)

    def _publicar_scan(self) -> None:
        alcances, ang_min, inc = self.mundo.scan()

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "lidar"
        msg.angle_min = float(ang_min)
        msg.angle_max = float(ang_min + inc * (len(alcances) - 1))
        msg.angle_increment = float(inc)
        msg.range_min = 0.05
        msg.range_max = float(self.mundo.config.lidar_alcance)
        # `inf` sobrevive ate aqui de proposito: e o que o LaserScan usa para
        # "sem retorno", e trocar por range_max faria a missao ver parede na
        # janela.
        msg.ranges = [float(d) for d in alcances]
        self.pub_scan.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    no = Sim2D()
    try:
        rclpy.spin(no)
    except (KeyboardInterrupt, SystemExit):
        # SystemExit e como o veredito para a simulacao no modo lote.
        pass
    finally:
        no.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
