"""
Testes do mapa e do ray casting.

Sem ROS, sem janela, sem drone. Estes numeros sao conferiveis a mao, e essa e a
razao de existirem: um erro no ray casting nao aparece como erro -- aparece como
uma missao que atravessa parede, ou que enxerga parede onde ha janela.
"""

import math

import pytest

from sim2d.mapa import Comodo, Janela, Mapa, Segmento, raycast


def quadrado(lado=1.0, janelas=None):
    """Comodo de `lado` metros com o canto sudoeste na origem."""
    return Comodo(id=0, nome="q", x=0.0, y=0.0,
                  largura=lado, altura=lado, janelas=janelas or {})


# ── Derivacao das paredes ───────────────────────────────────────────────────

def test_comodo_fechado_tem_quatro_paredes():
    assert len(quadrado().segmentos()) == 4


def test_janela_centrada_parte_a_parede_em_duas():
    c = quadrado(janelas={"sul": Janela(offset=0.5, largura=0.4)})
    segs = c.segmentos()
    assert len(segs) == 5, "tres paredes inteiras + duas metades da parede sul"


def test_janela_que_toma_a_parede_inteira_nao_deixa_coto():
    # Sem o cuidado com os extremos, sobrariam dois segmentos de comprimento
    # zero -- que o ray casting trataria como paredes degeneradas.
    c = quadrado(janelas={"sul": Janela(offset=0.5, largura=1.0)})
    assert len(c.segmentos()) == 3


def test_janela_encostada_num_canto_deixa_so_um_lado():
    c = quadrado(janelas={"sul": Janela(offset=0.2, largura=0.4)})
    assert len(c.segmentos()) == 4, "tres paredes + o unico coto restante"


def test_a_janela_fica_onde_o_offset_manda():
    """
    O defeito que um grafo de 0/1 nao consegue nem representar.

    O edital descreve janelas 'no canto esquerdo' e 'na metade inferior'. Se o
    mapa so soubesse que HA janela, o drone seria mandado para o meio da parede
    -- que e parede solida.
    """
    perto = quadrado(janelas={"sul": Janela(offset=0.2, largura=0.2)})
    longe = quadrado(janelas={"sul": Janela(offset=0.8, largura=0.2)})

    # Um raio para o sul a partir de y=0.2 passa pela janela do primeiro
    # e bate na parede do segundo.
    sul = [math.pi]
    assert math.isinf(raycast(perto.segmentos(), 0.5, 0.2, sul, 5.0)[0])
    assert raycast(longe.segmentos(), 0.5, 0.2, sul, 5.0)[0] == pytest.approx(0.5)


# ── Ray casting ─────────────────────────────────────────────────────────────

def test_do_centro_de_um_quadrado_as_quatro_distancias_sao_iguais():
    c = quadrado(lado=2.0)
    # norte, leste, sul, oeste
    angulos = [0.0, math.pi / 2, math.pi, -math.pi / 2]
    alcances = raycast(c.segmentos(), 1.0, 1.0, angulos, 10.0)
    for d in alcances:
        assert d == pytest.approx(1.0)


def test_fora_do_centro_as_distancias_denunciam_o_deslocamento():
    # E o sinal que a missao usa para se centralizar.
    c = quadrado(lado=2.0)
    alcances = raycast(c.segmentos(), 1.5, 1.0, [0.0, math.pi], 10.0)
    assert alcances[0] == pytest.approx(0.5), "norte mais perto"
    assert alcances[1] == pytest.approx(1.5), "sul mais longe"


def test_raio_que_sai_pela_janela_devolve_infinito():
    """
    `inf` significa SEM RETORNO, e nao 'parede no alcance maximo'.

    Tratar os dois como a mesma coisa faria a missao enxergar parede na janela
    -- exatamente onde ela precisa passar.
    """
    c = quadrado(lado=2.0, janelas={"norte": Janela(offset=1.0, largura=0.6)})
    assert math.isinf(raycast(c.segmentos(), 1.0, 1.0, [0.0], 10.0)[0])


def test_alcance_maximo_corta():
    c = quadrado(lado=100.0)
    assert math.isinf(raycast(c.segmentos(), 50.0, 50.0, [0.0], 5.0)[0])


def test_raio_paralelo_a_parede_nao_explode():
    seg = [Segmento(0.0, 0.0, 0.0, 5.0)]      # parede ao longo de y, em x=0
    alcances = raycast(seg, 1.0, 0.0, [math.pi / 2], 10.0)
    assert math.isinf(alcances[0])


def test_parede_atras_do_sensor_nao_conta():
    # Interseccao com t negativo e atras: se contasse, o LIDAR "veria" pelas
    # costas e a centralizacao daria numeros sem sentido.
    seg = [Segmento(-1.0, -5.0, -1.0, 5.0)]   # parede a 1 m ao sul
    assert math.isinf(raycast(seg, 0.0, 0.0, [0.0], 10.0)[0])
    assert raycast(seg, 0.0, 0.0, [math.pi], 10.0)[0] == pytest.approx(1.0)


# ── Mapa com varios comodos ─────────────────────────────────────────────────

def test_parede_compartilhada_nao_e_contada_duas_vezes():
    a = Comodo(id=0, nome="a", x=0.0, y=0.0, largura=1.0, altura=1.0)
    b = Comodo(id=1, nome="b", x=1.0, y=0.0, largura=1.0, altura=1.0)
    mapa = Mapa(comodos=[a, b])
    # 4 + 4 paredes, menos a compartilhada contada duas vezes.
    assert len(mapa.segmentos()) == 7


def test_comodo_em_encontra_o_certo():
    a = Comodo(id=0, nome="a", x=0.0, y=0.0, largura=1.0, altura=1.0)
    b = Comodo(id=1, nome="b", x=1.0, y=0.0, largura=1.0, altura=1.0)
    mapa = Mapa(comodos=[a, b])
    assert mapa.comodo_em(0.5, 0.5).nome == "a"
    assert mapa.comodo_em(1.5, 0.5).nome == "b"
    assert mapa.comodo_em(9.0, 9.0) is None


def test_centro_do_comodo():
    c = Comodo(id=0, nome="c", x=2.0, y=3.0, largura=1.0, altura=2.0)
    assert c.centro == pytest.approx((3.0, 3.5))


# ── Validacao: a janela esta mesmo aberta? ──────────────────────────────────

def _escrever(tmp_path, texto):
    p = tmp_path / "m.yaml"
    p.write_text(texto, encoding="utf-8")
    return str(p)


def test_vizinhos_que_concordam_carregam(tmp_path):
    caminho = _escrever(tmp_path, """
comodos:
  - {id: 0, nome: a, x: 0.0, y: 0.0, largura: 1.0, altura: 1.0,
     janelas: {norte: {offset: 0.5, largura: 0.4}}}
  - {id: 1, nome: b, x: 1.0, y: 0.0, largura: 1.0, altura: 1.0,
     janelas: {sul: {offset: 0.5, largura: 0.4}}}
""")
    from sim2d.mapa import carregar
    assert len(carregar(caminho).comodos) == 2


def test_vizinho_que_esquece_a_janela_e_erro(tmp_path):
    """
    O erro silencioso que esta validacao existe para pegar.

    O comodo 'a' diz que ha janela ao norte; o 'b' declara a mesma parede
    solida. A parede de 'b' continua no mapa e tapa a abertura -- sem nenhum
    aviso. O drone tentaria atravessar parede.
    """
    caminho = _escrever(tmp_path, """
comodos:
  - {id: 0, nome: a, x: 0.0, y: 0.0, largura: 1.0, altura: 1.0,
     janelas: {norte: {offset: 0.5, largura: 0.4}}}
  - {id: 1, nome: b, x: 1.0, y: 0.0, largura: 1.0, altura: 1.0}
""")
    from sim2d.mapa import carregar
    with pytest.raises(ValueError, match="TAPADA"):
        carregar(caminho)


def test_vizinhos_que_discordam_do_offset_e_erro(tmp_path):
    caminho = _escrever(tmp_path, """
comodos:
  - {id: 0, nome: a, x: 0.0, y: 0.0, largura: 1.0, altura: 1.0,
     janelas: {norte: {offset: 0.3, largura: 0.2}}}
  - {id: 1, nome: b, x: 1.0, y: 0.0, largura: 1.0, altura: 1.0,
     janelas: {sul: {offset: 0.7, largura: 0.2}}}
""")
    from sim2d.mapa import carregar
    with pytest.raises(ValueError, match="TAPADA"):
        carregar(caminho)


def test_janela_que_nao_cabe_na_parede_e_erro(tmp_path):
    caminho = _escrever(tmp_path, """
comodos:
  - {id: 0, nome: a, x: 0.0, y: 0.0, largura: 1.0, altura: 1.0,
     janelas: {norte: {offset: 0.9, largura: 0.6}}}
""")
    from sim2d.mapa import carregar
    with pytest.raises(ValueError, match="nao cabe"):
        carregar(caminho)


def test_o_mapa_de_exemplo_e_coerente():
    """
    O mapa que acompanha o pacote passa por todas as validacoes.

    Os mapas das FASES moram no pacote da fase -- um mapa e dado da missao, e
    uma copia dele aqui seria uma segunda planta para discordar da primeira.
    Este exemplo existe para o simulador ter o que rodar sozinho.
    """
    import pathlib
    from sim2d.mapa import carregar
    raiz = pathlib.Path(__file__).resolve().parent.parent
    mapa = carregar(str(raiz / "maps" / "exemplo.yaml"))
    assert len(mapa.comodos) == 2
    # A janela compartilhada nao esta centrada -- e o caso que importa.
    assert mapa.comodos[0].janelas["norte"].offset == 0.60
