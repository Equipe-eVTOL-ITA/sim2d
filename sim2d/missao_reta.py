"""
Missao de referencia: percorre uma lista de pontos, em malha aberta.

NAO E A FASE 4. E o menor programa possivel que fecha o laco -- arma, comanda
posicoes, chega ao alvo -- e existe por duas razoes:

  1. permite testar o `lote.py` e o simulador antes de a missao existir;
  2. quando a fase 4 falhar, responde se o problema e da missao ou do
     simulador. Se a reta tambem falha, o simulador esta errado.

Ela nao le o LIDAR e nao corrige nada. Se atravessar o labirinto assim, o mapa
esta certo e o percurso e geometricamente possivel -- que ja e uma informacao,
e e o piso contra o qual a navegacao de verdade sera comparada.
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import TrajectorySetpoint, VehicleCommand, VehicleOdometry


def _qos() -> QoSProfile:
    q = QoSProfile(depth=5)
    q.reliability = ReliabilityPolicy.BEST_EFFORT
    q.durability = DurabilityPolicy.VOLATILE
    return q


class MissaoReta(Node):

    def __init__(self):
        super().__init__("missao_reta")

        # Pontos achatados: [x0, y0, x1, y1, ...]. Achatado porque o ROS 2 nao
        # tem parametro de lista de listas.
        self.declare_parameter("pontos", [0.0, 0.0])
        self.declare_parameter("altura", -1.0)
        self.declare_parameter("tolerancia", 0.10)

        p = list(self.get_parameter("pontos").value)
        if len(p) % 2:
            raise ValueError("'pontos' precisa de pares x,y")
        self.pontos = [(p[i], p[i + 1]) for i in range(0, len(p), 2)]
        self.altura = float(self.get_parameter("altura").value)
        self.tol = float(self.get_parameter("tolerancia").value)

        qos = _qos()
        self.pub_sp = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", qos)
        self.pub_cmd = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", qos)
        self.create_subscription(
            VehicleOdometry, "/fmu/out/vehicle_odometry", self._odom, qos)

        self.pos = None
        self.i = 0
        self.n = 0
        self.create_timer(0.05, self._passo)
        self.get_logger().info(f"{len(self.pontos)} pontos")

    def _odom(self, msg: VehicleOdometry) -> None:
        self.pos = (msg.position[0], msg.position[1])

    def _armar(self) -> None:
        c = VehicleCommand()
        c.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        c.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        c.param1 = 1.0
        c.target_system = c.source_system = 1
        c.target_component = c.source_component = 1
        c.from_external = True
        self.pub_cmd.publish(c)

    def _passo(self) -> None:
        if self.pos is None:
            return

        self.n += 1
        if self.n < 20:
            # O PX4 exige setpoints ANTES de aceitar o armamento; o simulador
            # nao, mas a missao de referencia imita a sequencia real para nao
            # esconder esse requisito de quem se basear nela.
            self._enviar(self.pontos[0])
            return
        if self.n == 20:
            self._armar()

        if self.i >= len(self.pontos):
            rclpy.shutdown()
            return

        alvo = self.pontos[self.i]
        self._enviar(alvo)
        if math.hypot(self.pos[0] - alvo[0], self.pos[1] - alvo[1]) < self.tol:
            self.i += 1
            self.get_logger().info(f"ponto {self.i}/{len(self.pontos)}")

    def _enviar(self, alvo) -> None:
        sp = TrajectorySetpoint()
        sp.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        sp.position = [float(alvo[0]), float(alvo[1]), self.altura]
        sp.yaw = float("nan")
        self.pub_sp.publish(sp)


def main(args=None):
    rclpy.init(args=args)
    no = MissaoReta()
    try:
        rclpy.spin(no)
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
