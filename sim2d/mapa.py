"""
Mapa de paredes e ray casting. Puro: sem ROS, sem janela grafica.

Esta e a parte que decide o que o LIDAR "ve", e por isso e a que precisa estar
certa antes de qualquer outra coisa. Um erro aqui nao aparece como erro: aparece
como uma missao que atravessa parede ou que ve janela onde nao ha.

CONVENCAO DE EIXOS -- a mesma do voo, de proposito.

    x aponta para o NORTE (para cima na planta)
    y aponta para o LESTE (para a direita na planta)

E o plano x-y do FRD que o resto do workspace usa. Escolher aqui um sistema
"de desenho" (x para a direita, y para cima) economizaria confusao ao desenhar e
a devolveria com juros na hora de comparar com a odometria.

UMA FONTE SO PARA AS PAREDES.

O arquivo descreve COMODOS e as janelas de cada um. As paredes sao DERIVADAS
disso. A alternativa -- listar paredes e comodos separadamente -- deixaria os
dois desacordarem em silencio, que e exatamente o problema que o `evtol.repos`
existe para resolver no nivel do workspace.

Parede compartilhada entre dois comodos e declarada pelos dois. O carregador
confere que eles concordam: uma parede solida de um lado e com janela do outro e
erro, e um erro que so apareceria como o drone batendo.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable

import yaml

# Ordem canonica das paredes de um comodo retangular.
PAREDES = ("norte", "leste", "sul", "oeste")


@dataclass(frozen=True)
class Segmento:
    """Um trecho de parede, do ponto (x1, y1) ao (x2, y2)."""

    x1: float
    y1: float
    x2: float
    y2: float

    def como_tupla(self) -> tuple:
        return (self.x1, self.y1, self.x2, self.y2)


@dataclass
class Janela:
    """
    Abertura numa parede.

    `offset` e a posicao do CENTRO da janela ao longo da parede, em metros,
    medida a partir do canto de menor coordenada (oeste nas paredes norte/sul,
    sul nas paredes leste/oeste).

    Guardar o offset e nao so "tem janela" e o que impede o drone de ser mandado
    para o meio de uma parede solida: o edital da CBR 2026 descreve janelas "no
    canto esquerdo do comodo" e "na metade inferior", ou seja, NAO centradas.
    """

    offset: float
    largura: float


@dataclass
class Comodo:
    """Um comodo retangular, com o canto sudoeste em (x, y)."""

    id: int
    nome: str
    x: float
    y: float
    largura: float   # extensao em y (leste-oeste)
    altura: float    # extensao em x (norte-sul)
    janelas: dict = field(default_factory=dict)

    @property
    def centro(self) -> tuple[float, float]:
        return (self.x + self.altura / 2.0, self.y + self.largura / 2.0)

    def extensao_da_parede(self, parede: str) -> float:
        """Comprimento da parede, em metros."""
        return self.largura if parede in ("norte", "sul") else self.altura

    def segmentos(self) -> list[Segmento]:
        """
        As quatro paredes, ja recortadas onde ha janela.

        Parede sem janela vira um segmento. Parede com janela vira dois -- os
        pedacos de cada lado da abertura. Se a janela alcanca a ponta da parede,
        o pedaco correspondente e omitido em vez de virar um segmento de
        comprimento zero, que confundiria o ray casting.
        """
        n, s = self.x + self.altura, self.x           # coordenadas x
        oe, le = self.y, self.y + self.largura        # coordenadas y

        # Cada parede como (ponto inicial, ponto final), percorrida no sentido
        # de offset crescente.
        trilhos = {
            "norte": ((n, oe), (n, le)),
            "sul":   ((s, oe), (s, le)),
            "oeste": ((s, oe), (n, oe)),
            "leste": ((s, le), (n, le)),
        }

        saida: list[Segmento] = []
        for parede, ((ax, ay), (bx, by)) in trilhos.items():
            comprimento = self.extensao_da_parede(parede)
            janela = self.janelas.get(parede)

            if janela is None:
                saida.append(Segmento(ax, ay, bx, by))
                continue

            inicio = janela.offset - janela.largura / 2.0
            fim = janela.offset + janela.largura / 2.0

            def ponto(t: float) -> tuple[float, float]:
                """Ponto a `t` metros do inicio da parede."""
                frac = t / comprimento if comprimento else 0.0
                return (ax + (bx - ax) * frac, ay + (by - ay) * frac)

            if inicio > 1e-9:
                px, py = ponto(inicio)
                saida.append(Segmento(ax, ay, px, py))
            if fim < comprimento - 1e-9:
                px, py = ponto(fim)
                saida.append(Segmento(px, py, bx, by))

        return saida


@dataclass
class Mapa:
    comodos: list[Comodo]
    qrcodes: dict = field(default_factory=dict)

    def segmentos(self) -> list[Segmento]:
        """
        Todas as paredes do mapa, sem duplicatas.

        Comodos vizinhos declaram a parede comum duas vezes; as duas geram o
        mesmo segmento, e manter as duas so custaria tempo no ray casting.
        """
        vistos: dict[tuple, Segmento] = {}
        for comodo in self.comodos:
            for seg in comodo.segmentos():
                # Um segmento e o mesmo percorrido em qualquer sentido.
                chave = min(seg.como_tupla(), (seg.x2, seg.y2, seg.x1, seg.y1))
                chave = tuple(round(v, 6) for v in chave)
                vistos.setdefault(chave, seg)
        return list(vistos.values())

    def comodo_em(self, x: float, y: float) -> Comodo | None:
        """Qual comodo contem este ponto, se algum."""
        for c in self.comodos:
            if c.x <= x <= c.x + c.altura and c.y <= y <= c.y + c.largura:
                return c
        return None

    def limites(self) -> tuple[float, float, float, float]:
        """(x_min, y_min, x_max, y_max) de toda a planta."""
        xs = [c.x for c in self.comodos] + [c.x + c.altura for c in self.comodos]
        ys = [c.y for c in self.comodos] + [c.y + c.largura for c in self.comodos]
        return (min(xs), min(ys), max(xs), max(ys))


def carregar(caminho: str) -> Mapa:
    """Le um mapa de arquivo YAML, validando o que pode ser validado."""
    with open(caminho, encoding="utf-8") as f:
        bruto = yaml.safe_load(f) or {}

    comodos = []
    for i, c in enumerate(bruto.get("comodos") or []):
        janelas = {}
        for parede, j in (c.get("janelas") or {}).items():
            if parede not in PAREDES:
                raise ValueError(
                    f"comodo '{c.get('nome', i)}': parede '{parede}' nao existe. "
                    f"Use uma de {PAREDES}.")
            janelas[parede] = Janela(float(j["offset"]), float(j["largura"]))

        comodo = Comodo(
            id=int(c.get("id", i)),
            nome=str(c.get("nome", f"comodo_{i}")),
            x=float(c["x"]),
            y=float(c["y"]),
            largura=float(c["largura"]),
            altura=float(c["altura"]),
            janelas=janelas,
        )

        # A janela tem de caber na parede. Sem esta checagem, um offset errado
        # produz um segmento invertido e o ray casting passa a enxergar parede
        # onde nao ha -- ou pior, deixa de enxergar onde ha.
        for parede, j in janelas.items():
            extensao = comodo.extensao_da_parede(parede)
            if j.offset - j.largura / 2.0 < -1e-9 or j.offset + j.largura / 2.0 > extensao + 1e-9:
                raise ValueError(
                    f"comodo '{comodo.nome}', parede {parede}: janela em "
                    f"offset={j.offset} largura={j.largura} nao cabe numa parede "
                    f"de {extensao} m.")

        comodos.append(comodo)

    if not comodos:
        raise ValueError(f"{caminho}: nenhum comodo declarado.")

    mapa = Mapa(comodos=comodos, qrcodes=bruto.get("qrcodes") or {})
    _validar_janelas_abertas(mapa, caminho)
    return mapa


def _validar_janelas_abertas(mapa: Mapa, caminho: str) -> None:
    """
    Toda janela declarada tem de estar de fato ABERTA no mapa derivado.

    O erro que isto pega: comodos vizinhos compartilham uma parede e a declaram
    os DOIS. Se um diz que ha janela e o outro nao -- ou se os dois discordam do
    offset --, a parede do vizinho continua no mapa e tapa a abertura.

    Nada nisso da erro. O carregamento funciona, o desenho parece certo, e o
    LIDAR simplesmente ve parede onde a missao espera passar. O drone entao
    tenta atravessar uma parede solida, e o sintoma nao aponta para o mapa.

    O teste e direto: dispara um raio pelo MEIO de cada janela, perpendicular a
    parede, e confere que ele sai. Se bater em algo dentro da espessura da
    parede, alguem tapou a janela.
    """
    segmentos = mapa.segmentos()
    normais = {
        "norte": (1.0, 0.0),
        "sul": (-1.0, 0.0),
        "leste": (0.0, 1.0),
        "oeste": (0.0, -1.0),
    }

    for comodo in mapa.comodos:
        for parede, janela in comodo.janelas.items():
            # Ponto no meio da abertura, recuado 1 cm para dentro do comodo.
            if parede in ("norte", "sul"):
                px = comodo.x + (comodo.altura if parede == "norte" else 0.0)
                py = comodo.y + janela.offset
            else:
                px = comodo.x + janela.offset
                py = comodo.y + (comodo.largura if parede == "leste" else 0.0)

            nx, ny = normais[parede]
            origem_x, origem_y = px - nx * 0.01, py - ny * 0.01

            alcance = raycast(segmentos, origem_x, origem_y,
                              [math.atan2(ny, nx)], 0.05)[0]
            if not math.isinf(alcance):
                raise ValueError(
                    f"{caminho}: a janela do comodo '{comodo.nome}' na parede "
                    f"{parede} (offset={janela.offset}) esta TAPADA por uma "
                    f"parede a {alcance:.3f} m.\n"
                    f"      Quase sempre isto e o comodo vizinho declarando a "
                    f"mesma parede sem a janela, ou com outro offset. Os dois "
                    f"lados precisam concordar.")


def _interseccao_raio_segmento(
    ox: float, oy: float, dx: float, dy: float, seg: Segmento
) -> float | None:
    """
    Distancia da origem ate o segmento ao longo do raio, ou None se nao cruza.

    Resolve  origem + t*direcao = A + u*(B - A)  com t >= 0 e 0 <= u <= 1.
    """
    ax, ay = seg.x1, seg.y1
    bx, by = seg.x2 - seg.x1, seg.y2 - seg.y1

    denom = dx * by - dy * bx
    if abs(denom) < 1e-12:
        return None  # raio paralelo ao segmento

    t = ((ax - ox) * by - (ay - oy) * bx) / denom
    u = ((ax - ox) * dy - (ay - oy) * dx) / denom

    if t < 0.0 or not (0.0 <= u <= 1.0):
        return None
    return t


def distancia_ao_segmento(seg: Segmento, x: float, y: float) -> float:
    """
    Distancia do ponto ao segmento -- INCLUINDO as pontas.

    Existe porque medir colisao com raios nao funciona. Um raio perpendicular a
    uma parede com vao passa direto pelo vao, e os raios vizinhos batem longe:
    a QUINA do batente nunca e medida por nenhum deles.

    Medido: um drone de raio 0.30 atravessava uma janela de 0.60 m -- folga
    exatamente zero -- com 100% de sucesso, porque nenhum dos 16 raios chegava a
    tocar o batente. O numero saia otimista, e otimista e o pior sentido para um
    detector de colisao errar.
    """
    dx, dy = seg.x2 - seg.x1, seg.y2 - seg.y1
    n2 = dx * dx + dy * dy
    if n2 < 1e-18:
        return math.hypot(x - seg.x1, y - seg.y1)
    # Projecao do ponto no segmento, presa entre as pontas.
    t = max(0.0, min(1.0, ((x - seg.x1) * dx + (y - seg.y1) * dy) / n2))
    return math.hypot(x - (seg.x1 + t * dx), y - (seg.y1 + t * dy))


def raycast(
    mapa_ou_segmentos: Mapa | Iterable[Segmento],
    x: float,
    y: float,
    angulos: Iterable[float],
    alcance_max: float,
) -> list[float]:
    """
    Simula um LIDAR 2D: um alcance por angulo, em metros.

    `angulos` sao ABSOLUTOS no referencial do mapa (ja somados a guinada do
    drone). Devolver `inf` para raio que nao encontra nada e proposital: e o que
    o `sensor_msgs/LaserScan` significa por "sem retorno", e um algoritmo que
    trate isso como "parede a alcance_max" vai enxergar parede na janela.
    """
    segmentos = (mapa_ou_segmentos.segmentos()
                 if isinstance(mapa_ou_segmentos, Mapa)
                 else list(mapa_ou_segmentos))

    alcances = []
    for ang in angulos:
        dx, dy = math.cos(ang), math.sin(ang)
        melhor = math.inf
        for seg in segmentos:
            t = _interseccao_raio_segmento(x, y, dx, dy, seg)
            if t is not None and t < melhor:
                melhor = t
        alcances.append(melhor if melhor <= alcance_max else math.inf)
    return alcances
