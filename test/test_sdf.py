"""
Testes do gerador do mundo do Gazebo.

O que se trava aqui e a CONVERSAO DE EIXOS. O mapa usa x=norte, y=leste (o plano
do FRD); o Gazebo usa ENU, x=leste, y=norte. Trocar os dois nao da erro nenhum
-- da um labirinto espelhado, que parece plausivel na tela e poe todas as
janelas do lado errado. Por isso os comodos daqui sao assimetricos: num quadrado
a troca e invisivel.
"""

import math
import xml.etree.ElementTree as ET

import pytest

from sim2d.mapa import Comodo, Janela, Mapa
from sim2d.sdf import gerar_sdf


def mapa_assimetrico():
    """Um comodo de 6 m (norte-sul) por 2 m (leste-oeste), longe da origem."""
    c = Comodo(id=0, nome="t", x=10.0, y=20.0, largura=2.0, altura=6.0)
    return Mapa(comodos=[c])


def poses(texto):
    """As poses de todas as paredes, como tuplas de float."""
    raiz = ET.fromstring(texto)
    fora = []
    for m in raiz.iter("model"):
        if not m.get("name", "").startswith("parede_"):
            continue
        fora.append(tuple(float(v) for v in m.find("pose").text.split()))
    return fora


def tamanhos(texto):
    raiz = ET.fromstring(texto)
    fora = []
    for m in raiz.iter("model"):
        if not m.get("name", "").startswith("parede_"):
            continue
        caixa = m.find("./link/collision/geometry/box/size")
        fora.append(tuple(float(v) for v in caixa.text.split()))
    return fora


# ── Estrutura ───────────────────────────────────────────────────────────────

def test_o_sdf_e_xml_valido():
    ET.fromstring(gerar_sdf(mapa_assimetrico()))


def test_uma_parede_por_segmento():
    m = mapa_assimetrico()
    assert len(poses(gerar_sdf(m))) == len(m.segmentos()) == 4


def test_a_janela_tira_parede_do_mundo():
    """
    O vao tem de existir no Gazebo tambem.

    Se a janela sumisse aqui, o drone atravessaria no sim2d e bateria no
    Gazebo -- e cada arquivo estaria certo sozinho.
    """
    c = Comodo(id=0, nome="t", x=0.0, y=0.0, largura=2.0, altura=2.0,
               janelas={"norte": Janela(offset=1.0, largura=0.6)})
    m = Mapa(comodos=[c])
    # Tres paredes inteiras mais os dois cotos da parede norte.
    assert len(poses(gerar_sdf(m))) == 5


# ── A conversao de eixos ────────────────────────────────────────────────────

def test_os_eixos_trocam_do_mapa_para_o_gazebo():
    """
    O defeito que um comodo quadrado esconderia.

    O comodo vai de x=10 a x=16 (norte-sul) e de y=20 a y=22 (leste-oeste). No
    Gazebo isso tem de virar x de 20 a 22 e y de 10 a 16. Esquecer a troca da
    um labirinto espelhado, plausivel na tela e errado em toda janela.
    """
    p = poses(gerar_sdf(mapa_assimetrico()))
    xs = [q[0] for q in p]
    ys = [q[1] for q in p]

    # O centro do comodo no mapa e (13, 21); no Gazebo, (21, 13).
    assert min(xs) == pytest.approx(20.0)
    assert max(xs) == pytest.approx(22.0)
    assert min(ys) == pytest.approx(10.0)
    assert max(ys) == pytest.approx(16.0)


def test_a_guinada_acompanha_a_troca_de_eixos():
    """
    A rotacao inverte de sinal junto com os eixos.

    No mapa o angulo cresce do norte para o leste; no ENU, do leste para o
    norte. Manter o mesmo sinal deixa as paredes nas posicoes certas e com a
    orientacao errada -- e uma parede de 6 m deitada atravessada nao e sutil.
    """
    # Parede oeste do comodo: vai de (10,20) a (16,20), ou seja, ao longo do
    # NORTE. No Gazebo ela tem de ficar ao longo do proprio eixo y.
    texto = gerar_sdf(mapa_assimetrico())
    for pose, tam in zip(poses(texto), tamanhos(texto)):
        comprimento = tam[0]
        yaw = pose[5]
        if comprimento == pytest.approx(6.0):
            # Deitada ao longo de y do Gazebo: yaw de +-90 graus.
            assert abs(math.cos(yaw)) == pytest.approx(0.0, abs=1e-6)
        elif comprimento == pytest.approx(2.0):
            # Ao longo de x do Gazebo.
            assert abs(math.sin(yaw)) == pytest.approx(0.0, abs=1e-6)


def test_o_comprimento_da_caixa_e_o_do_segmento():
    tam = tamanhos(gerar_sdf(mapa_assimetrico(), espessura=0.07, altura=1.2))
    comprimentos = sorted(t[0] for t in tam)
    assert comprimentos == pytest.approx([2.0, 2.0, 6.0, 6.0])
    for t in tam:
        assert t[1] == pytest.approx(0.07)
        assert t[2] == pytest.approx(1.2)


def test_as_paredes_ficam_apoiadas_no_chao():
    for pose in poses(gerar_sdf(mapa_assimetrico(), altura=1.5)):
        assert pose[2] == pytest.approx(0.75), "centro na metade da altura"


# ── O escuro ────────────────────────────────────────────────────────────────

def test_o_mundo_e_escuro_por_padrao():
    """
    A prova acontece sem iluminacao.

    Um mundo claro esconderia justamente a razao de esta fase usar LIDAR em vez
    de camera -- e o teste em Gazebo pareceria mais facil do que a arena e.
    """
    raiz = ET.fromstring(gerar_sdf(mapa_assimetrico()))
    difuso = raiz.find(".//light/diffuse").text.split()
    assert float(difuso[0]) < 0.1

    claro = ET.fromstring(gerar_sdf(mapa_assimetrico(), escuro=False))
    assert float(claro.find(".//light/diffuse").text.split()[0]) > 0.5
