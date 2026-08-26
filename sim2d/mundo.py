"""
A fisica do simulador: onde o drone esta de verdade, e o que ele acha que sabe.

Puro, como o mapa. Sem ROS, sem janela -- o que permite rodar mil passos de
simulacao num teste de milissegundos.

A DISTINCAO QUE FAZ ESTE SIMULADOR VALER ALGUMA COISA

Ha duas posicoes aqui, e elas nao sao a mesma:

    `estimada`    o que o PX4 acha que sabe, e o que sai como odometria para a
                  missao. E NELA que a malha de controle fecha: comandar
                  `x = 3.0` leva a estimada a 3.0, e nao o drone.

    `verdade`     onde o drone realmente esta -- a estimada menos o erro
                  acumulado. E dela que o LIDAR enxerga o mundo, e e contra ela
                  que se decide se bateu na parede.

O SENTIDO DA SETA IMPORTA. Se a fisica levasse a VERDADE ate o setpoint e a
estimada e que derivasse a partir dela, a deriva seria inofensiva: o drone
voaria certo e so a missao ficaria confusa. No voo e o contrario -- a missao
fica convencida de que chegou, e o drone e que esta 15 cm para o lado, dentro de
uma janela de 60 cm.

Com a deriva ligada, o simulador passa a fazer a pergunta certa: a missao
percebe que se perdeu e se recentraliza pelo LIDAR, ou vai batendo?
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from .mapa import Mapa, distancia_ao_segmento, raycast


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0      # NED: negativo e para cima
    yaw: float = 0.0


@dataclass
class Config:
    """Parametros da simulacao. Tudo em SI, angulos em radianos."""

    # Dinamica -- deliberadamente simples: o PX4 real fecha a malha, e o que
    # nos interessa aqui e a logica da missao, nao a resposta dos motores.
    vel_max: float = 0.6            # m/s
    vel_yaw_max: float = 1.0        # rad/s

    # LIDAR
    lidar_n_raios: int = 360
    lidar_alcance: float = 8.0
    lidar_ruido: float = 0.01       # desvio padrao, metros

    # Deriva da odometria PUBLICADA, em relacao a verdadeira.
    #
    # `deriva_por_metro` e o erro acumulado a cada metro percorrido; e o modo de
    # falha tipico de odometria sem referencia absoluta. `ruido_odom` e o jitter
    # instantaneo, que atrapalha bem menos.
    deriva_por_metro: float = 0.0
    deriva_yaw_por_rad: float = 0.0
    ruido_odom: float = 0.0

    # Colisao: raio do drone. Com comodos de 0,95 m isto NAO e detalhe.
    raio_drone: float = 0.20

    # Onde a missao precisa chegar para o lote contar como sucesso. Sem alvo, o
    # simulador nao julga -- so registra colisao.
    #
    # E medido contra a VERDADE, nunca contra a estimada. Uma missao que deriva
    # e acha que chegou nao chegou, e essa distincao e o motivo de o lote
    # existir: sem ela, quanto pior a odometria, mais "sucessos".
    alvo_x: float | None = None
    alvo_y: float | None = None
    alvo_raio: float = 0.30

    semente: int | None = None


class Mundo:
    """Estado da simulacao, avancado em passos de tempo fixos."""

    def __init__(self, mapa: Mapa, config: Config, inicio: Pose | None = None):
        self.mapa = mapa
        self.config = config
        self.segmentos = mapa.segmentos()
        self.verdade = inicio or Pose()
        self.rng = random.Random(config.semente)

        # A estimada comeca igual a verdade: no instante da decolagem o EKF
        # acabou de ser referenciado. A partir dai elas divergem.
        self.estimada = Pose(self.verdade.x, self.verdade.y,
                             self.verdade.z, self.verdade.yaw)

        self.alvo: Pose | None = None
        self.armado = False
        self.colidiu = False
        self.distancia_percorrida = 0.0

    # ── Comandos ────────────────────────────────────────────────────────────

    def comandar(self, x: float, y: float, z: float, yaw: float | None) -> None:
        """Setpoint de posicao em NED. `yaw` None mantem o atual."""
        self.alvo = Pose(x, y, z, self.verdade.yaw if yaw is None else yaw)

    # ── Avanco ──────────────────────────────────────────────────────────────

    def passo(self, dt: float) -> None:
        """
        Avanca a simulacao.

        A MALHA FECHA NA ESTIMATIVA, NAO NA VERDADE -- e este e o ponto todo.

        Comandar `x = 3.0` nao poe o drone em x = 3.0: poe a ESTIMATIVA do PX4
        em 3.0, e o drone fica onde a estimativa estiver errada. Um simulador
        que levasse a verdade ate o setpoint faria a deriva ser inofensiva: o
        drone voaria certo e so a missao ficaria confusa. No voo e o contrario
        -- a missao fica convencida de que esta no lugar, e o drone e que bate
        na parede.
        """
        if not self.armado or self.alvo is None or self.colidiu:
            return

        antes_x, antes_y = self.verdade.x, self.verdade.y
        est_x, est_y = self.estimada.x, self.estimada.y
        est_yaw = self.estimada.yaw

        # Aproxima do alvo com velocidade limitada. Nao ha inercia: o PX4 real
        # tem, mas modela-la aqui daria uma falsa sensacao de fidelidade sem
        # mudar nenhuma decisao da missao.
        for eixo in ("x", "y", "z"):
            atual = getattr(self.estimada, eixo)
            desejado = getattr(self.alvo, eixo)
            passo_max = self.config.vel_max * dt
            delta = max(-passo_max, min(passo_max, desejado - atual))
            setattr(self.estimada, eixo, atual + delta)

        erro_yaw = _normalizar(self.alvo.yaw - self.estimada.yaw)
        passo_yaw = self.config.vel_yaw_max * dt
        self.estimada.yaw = _normalizar(
            self.estimada.yaw + max(-passo_yaw, min(passo_yaw, erro_yaw)))

        self._acumular_deriva(
            math.hypot(self.estimada.x - est_x, self.estimada.y - est_y),
            abs(_normalizar(self.estimada.yaw - est_yaw)))
        self._projetar_verdade()

        self.distancia_percorrida += math.hypot(self.verdade.x - antes_x,
                                                self.verdade.y - antes_y)
        self._checar_colisao()

    def _acumular_deriva(self, andou: float, girou: float) -> None:
        """
        Quanto a estimativa ja se afastou da verdade.

        A deriva e aplicada numa direcao ALEATORIA mas fixa por execucao (o
        gerador tem semente), porque odometria real deriva de forma
        sistematica, nao aleatoria a cada amostra. Uma deriva que sorteia
        direcao a cada passo se cancela na media e nao testa nada.
        """
        if not hasattr(self, "_dir_deriva"):
            self._dir_deriva = self.rng.uniform(-math.pi, math.pi)
            self._sinal_yaw = self.rng.choice((-1.0, 1.0))

        erro = andou * self.config.deriva_por_metro
        self._acc_x = getattr(self, "_acc_x", 0.0) + erro * math.cos(self._dir_deriva)
        self._acc_y = getattr(self, "_acc_y", 0.0) + erro * math.sin(self._dir_deriva)
        self._acc_yaw = getattr(self, "_acc_yaw", 0.0) + \
            girou * self.config.deriva_yaw_por_rad * self._sinal_yaw

    def _projetar_verdade(self) -> None:
        """
        Onde o drone realmente esta: a estimativa menos o erro acumulado.

        O `ruido_odom` entra AQUI, na verdade, e nao na estimativa publicada. E
        onde ele aparece no voo: o controlador persegue uma estimativa que
        treme, e quem treme e o drone. Somado so a leitura, ele nao mexeria em
        nada e o parametro seria decorativo.
        """
        j = self.config.ruido_odom
        self.verdade.x = self.estimada.x - self._acc_x + self.rng.gauss(0, j)
        self.verdade.y = self.estimada.y - self._acc_y + self.rng.gauss(0, j)
        self.verdade.z = self.estimada.z + self.rng.gauss(0, j)
        self.verdade.yaw = _normalizar(self.estimada.yaw - self._acc_yaw)

    def _checar_colisao(self) -> None:
        """
        Bateu se alguma parede esta a menos de um raio de distancia.

        Distancia PONTO-SEGMENTO, e nao raios. A primeira versao lancava 16
        raios, e raio nao enxerga quina: um raio perpendicular a uma parede com
        vao passa direto pelo vao, e os vizinhos batem longe. A quina do batente
        nao era medida por nenhum deles.

        Medido: um drone de raio 0.30 atravessava uma janela de 0.60 m -- folga
        exatamente zero -- com 100% de sucesso. O simulador dizia que cabia um
        drone que raspa nos dois batentes ao mesmo tempo.
        """
        r = self.config.raio_drone
        for seg in self.segmentos:
            if distancia_ao_segmento(seg, self.verdade.x, self.verdade.y) <= r:
                self.colidiu = True
                return

    # ── Sensores ────────────────────────────────────────────────────────────

    def scan(self) -> tuple[list[float], float, float]:
        """
        Um giro do LIDAR: (alcances, angulo_inicial, incremento).

        Os angulos sao relativos ao CORPO do drone, como num LIDAR de verdade
        montado nele. Quem consome precisa somar a guinada para ter angulos de
        mundo -- e errar isso e uma das formas mais faceis de o algoritmo de
        centralizacao dar numeros plausiveis e errados.

        ANTI-HORARIO, y para a ESQUERDA -- o padrao do `sensor_msgs/LaserScan`
        (REP-103), e o que o LIDAR do Gazebo publica de verdade.

        Daqui sai o `yaw - a` abaixo, e nao `yaw + a`. O mapa esta em NED (x
        norte, y leste), onde o angulo cresce do norte para o leste, ou seja no
        sentido HORARIO visto de cima. Um angulo de corpo anti-horario `a`
        aponta, portanto, para o rumo NED `yaw - a`.

        ESTE SIMULADOR JA ESPELHOU A REALIDADE, e custou um voo. Ele emitia
        `yaw + a`, o `scan_fit` lia na mesma convencao trocada, e os testes
        dele tambem: os tres concordavam entre si. Contra o Gazebo o sinal do
        residuo de guinada inverteu, a centralizacao passou a comandar o DOBRO
        do desalinhamento, e o drone girou ate colidir em meio segundo.

        A licao e a razao de existir deste comentario: um simulador que erra a
        convencao do sensor nao acusa nada -- ele valida o erro.
        """
        n = self.config.lidar_n_raios
        inc = 2.0 * math.pi / n
        ang_min = -math.pi

        angulos_mundo = [self.verdade.yaw - (ang_min + i * inc) for i in range(n)]
        alcances = raycast(self.segmentos, self.verdade.x, self.verdade.y,
                           angulos_mundo, self.config.lidar_alcance)

        if self.config.lidar_ruido > 0.0:
            alcances = [d if math.isinf(d)
                        else max(0.0, d + self.rng.gauss(0, self.config.lidar_ruido))
                        for d in alcances]
        return alcances, ang_min, inc

    # ── Consulta ────────────────────────────────────────────────────────────

    def comodo_atual(self):
        return self.mapa.comodo_em(self.verdade.x, self.verdade.y)

    @property
    def erro_de_localizacao(self) -> float:
        """Quanto a odometria publicada esta mentindo, em metros."""
        return math.hypot(self.estimada.x - self.verdade.x,
                          self.estimada.y - self.verdade.y)

    @property
    def chegou(self) -> bool:
        """
        Diz se a VERDADE entrou no circulo do alvo.

        Deliberadamente contra a verdade e nao contra a estimada: uma missao que
        derivou e acredita ter chegado nao chegou. Julgar pela estimada faria a
        taxa de sucesso subir junto com a deriva -- o lote mediria o proprio
        erro e chamaria de acerto.
        """
        if self.config.alvo_x is None or self.config.alvo_y is None:
            return False
        return math.hypot(self.verdade.x - self.config.alvo_x,
                          self.verdade.y - self.config.alvo_y) <= self.config.alvo_raio

    @property
    def resultado(self) -> str:
        """`colisao`, `sucesso` ou `andando`. Quem decide o timeout e o lote."""
        if self.colidiu:
            return "colisao"
        if self.chegou:
            return "sucesso"
        return "andando"


def _normalizar(a: float) -> float:
    """Angulo para (-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a
