"""
Testes da fisica do simulador.

O que se trava aqui e o COMPORTAMENTO DO SIMULADOR, e nao o da missao. Um
simulador que mente de forma errada -- que nao deriva quando devia, ou que
deriva de um jeito que se cancela -- produz confianca falsa: a missao passa nos
testes e falha no voo, e ninguem sabe por que.
"""

import math

import pytest

from sim2d.mapa import Comodo, Janela, Mapa
from sim2d.mundo import Config, Mundo, Pose


def sala(lado=4.0, janelas=None):
    c = Comodo(id=0, nome="s", x=0.0, y=0.0, largura=lado, altura=lado,
               janelas=janelas or {})
    return Mapa(comodos=[c])


def mundo(cfg=None, inicio=None, lado=4.0):
    return Mundo(sala(lado), cfg or Config(semente=1),
                 inicio or Pose(2.0, 2.0, -1.0, 0.0))


def apontar(m, graus):
    """
    Poe as DUAS poses na mesma proa.

    Mexer so na verdade nao muda o voo: a malha fecha na estimada. Sem a
    estimada, o drone continuaria girando a partir de onde o PX4 acha que
    esta, e o teste mediria outra coisa.
    """
    m.verdade.yaw = m.estimada.yaw = math.radians(graus)


# ── Movimento ───────────────────────────────────────────────────────────────

def test_desarmado_nao_se_move():
    m = mundo()
    m.comandar(3.0, 2.0, -1.0, 0.0)
    for _ in range(100):
        m.passo(0.05)
    assert m.verdade.x == pytest.approx(2.0)


def test_armado_vai_ate_o_alvo():
    m = mundo()
    m.armado = True
    m.comandar(3.0, 2.5, -1.0, 0.0)
    for _ in range(200):
        m.passo(0.05)
    assert m.verdade.x == pytest.approx(3.0, abs=1e-3)
    assert m.verdade.y == pytest.approx(2.5, abs=1e-3)


def test_velocidade_e_limitada():
    m = mundo(Config(vel_max=0.5, semente=1))
    m.armado = True
    m.comandar(100.0, 2.0, -1.0, 0.0)
    m.passo(1.0)
    assert m.verdade.x == pytest.approx(2.5), "0.5 m/s durante 1 s"


def test_guinada_toma_o_caminho_curto():
    """
    A guinada toma o caminho curto.

    De -170 para +170 graus sao 20 graus cruzando +-pi, e nao 340 no sentido
    oposto.

    O passo de guinada e pequeno de proposito: com um passo grande o drone
    chegaria ao alvo de uma vez e o teste nao distinguiria os dois caminhos.
    """
    m = mundo(Config(vel_yaw_max=0.2, semente=1))   # 0.01 rad por passo
    m.armado = True
    apontar(m, -170)
    m.comandar(2.0, 2.0, -1.0, math.radians(170))
    m.passo(0.05)

    # Girou no sentido NEGATIVO, afastando-se de -170 em direcao a -180.
    assert m.verdade.yaw < math.radians(-170), \
        f"deveria cruzar -pi, mas foi para {math.degrees(m.verdade.yaw):.1f} graus"


def test_guinada_chega_ao_alvo_cruzando_pi():
    """O caminho curto termina no alvo, e nao 340 graus depois."""
    m = mundo(Config(vel_yaw_max=1.0, semente=1))
    m.armado = True
    apontar(m, -170)
    m.comandar(2.0, 2.0, -1.0, math.radians(170))
    for _ in range(100):
        m.passo(0.05)
    assert m.verdade.yaw == pytest.approx(math.radians(170), abs=1e-3)


# ── A odometria que mente ───────────────────────────────────────────────────

def test_sem_deriva_a_estimada_e_a_verdade():
    m = mundo(Config(semente=1))
    m.armado = True
    m.comandar(3.5, 2.0, -1.0, 0.0)
    for _ in range(200):
        m.passo(0.05)
    assert m.erro_de_localizacao == pytest.approx(0.0, abs=1e-9)


def test_com_deriva_o_erro_cresce_com_a_distancia():
    """
    O que faz este simulador valer alguma coisa.

    Sem deriva, a missao acerta sempre e o teste nao diz nada sobre voo real,
    onde a odometria sem GPS se afasta da verdade.
    """
    m = mundo(Config(deriva_por_metro=0.05, semente=7))
    m.armado = True
    m.comandar(3.5, 2.0, -1.0, 0.0)
    for _ in range(300):
        m.passo(0.05)

    andou = m.distancia_percorrida
    assert andou > 1.0
    # 5 cm por metro percorrido, com folga para o passo discreto.
    assert m.erro_de_localizacao == pytest.approx(0.05 * andou, rel=0.2)


def test_a_deriva_tem_direcao_fixa_e_nao_se_cancela():
    """
    A deriva tem direcao fixa por execucao.

    Uma que sorteasse direcao a cada passo se anularia na media -- e nao
    testaria nada. Odometria real erra de forma sistematica.
    """
    m = mundo(Config(deriva_por_metro=0.05, semente=3))
    m.armado = True
    m.comandar(3.5, 2.0, -1.0, 0.0)

    erros = []
    for i in range(300):
        m.passo(0.05)
        if i % 50 == 49:
            erros.append(m.erro_de_localizacao)

    # Monotonicamente crescente enquanto o drone anda.
    assert erros == sorted(erros), f"o erro deveria so crescer: {erros}"


def test_a_deriva_desloca_o_drone_e_nao_so_a_leitura():
    """
    O SENTIDO DA SETA. Errei este uma vez e vale travar.

    A malha fecha na ESTIMADA: o setpoint leva a estimativa do PX4 ao alvo, e o
    drone fica deslocado pelo erro acumulado. Se a fisica levasse a VERDADE ao
    setpoint e a estimada e que derivasse, a deriva seria inofensiva -- o drone
    voaria certo, so a missao ficaria confusa, e nenhuma quantidade de deriva
    faria ele encostar numa parede. O simulador validaria a logica e esconderia
    o unico risco que importa.
    """
    m = mundo(Config(deriva_por_metro=0.2, semente=5))
    m.armado = True
    m.comandar(3.0, 2.0, -1.0, 0.0)
    for _ in range(300):
        m.passo(0.05)

    assert m.estimada.x == pytest.approx(3.0, abs=1e-3), \
        "o PX4 leva a PROPRIA estimativa ao setpoint"
    assert abs(m.verdade.x - 3.0) > 0.05 or abs(m.verdade.y - 2.0) > 0.05, \
        "e o drone fica fora do setpoint, que e o que faz a deriva ser perigosa"


def test_a_verdade_e_que_alimenta_o_lidar():
    """
    O LIDAR enxerga o MUNDO, e nao a estimativa.

    Se ele fosse alimentado pela odometria, a deriva ficaria invisivel para a
    missao -- e o simulador estaria escondendo exatamente o que deveria expor.
    """
    m = mundo(Config(deriva_por_metro=0.5, semente=5), lado=4.0)
    m.armado = True
    m.comandar(3.0, 2.0, -1.0, 0.0)
    for _ in range(200):
        m.passo(0.05)

    assert m.erro_de_localizacao > 0.1, "a estimada saiu do lugar"

    alcances, ang_min, inc = m.scan()
    # Raio para a frente do corpo (yaw=0 -> norte): distancia real ate a parede.
    i_norte = int((0.0 - ang_min) / inc)
    assert alcances[i_norte] == pytest.approx(4.0 - m.verdade.x, abs=0.05)


# ── Colisao ─────────────────────────────────────────────────────────────────

def test_bater_na_parede_e_registrado():
    m = mundo(Config(raio_drone=0.2, semente=1))
    m.armado = True
    m.comandar(10.0, 2.0, -1.0, 0.0)   # direto contra a parede norte
    for _ in range(400):
        m.passo(0.05)
    assert m.colidiu


def test_passar_pela_janela_nao_e_colisao():
    janelas = {"norte": Janela(offset=2.0, largura=1.0)}
    m = Mundo(sala(4.0, janelas), Config(raio_drone=0.2, semente=1),
              Pose(2.0, 2.0, -1.0, 0.0))
    m.armado = True
    m.comandar(4.5, 2.0, -1.0, 0.0)    # atravessa a janela centrada
    for _ in range(400):
        m.passo(0.05)
    assert not m.colidiu
    assert m.verdade.x == pytest.approx(4.5, abs=0.05)


def test_o_drone_que_nao_cabe_no_vao_bate_no_batente():
    """
    O defeito que fazia o simulador ser otimista.

    A primeira versao media colisao com 16 raios. Raio nao enxerga QUINA: o
    perpendicular a uma parede com vao passa direto pelo vao, e os vizinhos
    batem longe. O batente nao era medido por nenhum deles.

    O raio de 0,32 nao e arbitrario: e onde as duas implementacoes DISCORDAM.
    Contra um vao de 0,60 m -- meio vao de 0,30 --, ele interfere 2 cm de cada
    lado. Os 16 raios deixam passar; a distancia ponto-segmento acusa. Medido:
    a faixa de discordancia vai de 0,30 a 0,32, e de 0,33 em diante ate os raios
    acusam.

    Dois centimetros parecem pouco, mas as folgas desta fase sao de dez. E
    otimista e o pior sentido para um detector de colisao errar, porque o numero
    que sai dele e usado para decidir se a fase e possivel.
    """
    janelas = {"norte": Janela(offset=2.0, largura=0.60)}
    m = Mundo(sala(4.0, janelas), Config(raio_drone=0.32, semente=1),
              Pose(2.0, 2.0, -1.0, 0.0))
    m.armado = True
    m.comandar(4.5, 2.0, -1.0, 0.0)   # direto pelo meio do vao
    for _ in range(400):
        m.passo(0.05)
    assert m.colidiu, "0,60 m de vao nao passa um drone de 0,60 m de envergadura"


def test_um_drone_menor_passa_pelo_mesmo_vao():
    """O contraponto: o teste de cima so vale se houver folga que passe."""
    janelas = {"norte": Janela(offset=2.0, largura=0.60)}
    m = Mundo(sala(4.0, janelas), Config(raio_drone=0.20, semente=1),
              Pose(2.0, 2.0, -1.0, 0.0))
    m.armado = True
    m.comandar(4.5, 2.0, -1.0, 0.0)
    for _ in range(400):
        m.passo(0.05)
    assert not m.colidiu
    assert m.verdade.x == pytest.approx(4.5, abs=0.05)


def test_depois_de_bater_o_drone_para():
    m = mundo(Config(raio_drone=0.2, semente=1))
    m.armado = True
    m.comandar(10.0, 2.0, -1.0, 0.0)
    for _ in range(400):
        m.passo(0.05)
    onde = m.verdade.x
    for _ in range(100):
        m.passo(0.05)
    assert m.verdade.x == pytest.approx(onde), "colisao congela a simulacao"


# ── O veredito que o modo lote conta ────────────────────────────────────────

def test_sem_alvo_o_simulador_nao_julga():
    m = mundo()
    assert m.resultado == "andando"
    assert not m.chegou


def test_chegar_ao_alvo_e_sucesso():
    m = mundo(Config(alvo_x=3.0, alvo_y=2.0, alvo_raio=0.3, semente=1))
    m.armado = True
    m.comandar(3.0, 2.0, -1.0, 0.0)
    for _ in range(200):
        m.passo(0.05)
    assert m.resultado == "sucesso"


def test_colisao_vence_o_sucesso():
    """Bater a caminho do alvo e falha, mesmo que o alvo fosse alcancavel."""
    m = mundo(Config(raio_drone=0.2, alvo_x=10.0, alvo_y=2.0, semente=1))
    m.armado = True
    m.comandar(10.0, 2.0, -1.0, 0.0)
    for _ in range(400):
        m.passo(0.05)
    assert m.resultado == "colisao"


def test_o_veredito_e_dado_pela_verdade_e_nao_pela_estimada():
    """
    O teste que impede o lote de medir o proprio erro.

    Com deriva grande, a missao comanda o alvo, a ESTIMADA chega la -- e a
    verdade fica para tras. Se `chegou` olhasse a estimada, a taxa de sucesso
    subiria quanto pior fosse a odometria, que e o oposto do que se quer medir.
    """
    m = mundo(Config(deriva_por_metro=0.4, alvo_x=3.0, alvo_y=2.0,
                     alvo_raio=0.2, semente=11))
    m.armado = True
    m.comandar(3.0, 2.0, -1.0, 0.0)
    for _ in range(400):
        m.passo(0.05)

    d_estimada = math.hypot(m.estimada.x - 3.0, m.estimada.y - 2.0)
    d_verdade = math.hypot(m.verdade.x - 3.0, m.verdade.y - 2.0)

    # A malha fechou na estimada: o PX4 acha que pousou no alvo, exatamente.
    assert d_estimada == pytest.approx(0.0, abs=1e-3)
    # E o drone esta bem longe dele. Este e o caso real: nao ha aviso nenhum.
    assert d_verdade > m.config.alvo_raio, \
        "a deriva precisa passar do raio do alvo para o teste distinguir"

    assert not m.chegou, \
        "julgar pela estimada faria a taxa de sucesso subir com a deriva"
    assert m.resultado != "sucesso"


# ── LIDAR ───────────────────────────────────────────────────────────────────

def test_o_scan_e_relativo_ao_corpo():
    """
    Os angulos do scan sao do CORPO, como num LIDAR montado no drone.

    Somar a guinada e responsabilidade de quem consome -- e esquecer disso e
    uma das formas mais faceis de a centralizacao dar numeros plausiveis e
    errados.
    """
    m = mundo(Config(lidar_ruido=0.0, semente=1))
    m.verdade.yaw = math.pi / 2          # apontado para leste

    alcances, ang_min, inc = m.scan()
    i_frente = int((0.0 - ang_min) / inc)
    # A frente do corpo agora aponta para o leste: 2 m ate a parede em y=4.
    assert alcances[i_frente] == pytest.approx(2.0, abs=0.05)


def test_o_ruido_do_lidar_nao_inventa_retorno():
    # `inf` significa sem retorno; ruido nao pode transformar isso num numero.
    janelas = {"norte": Janela(offset=2.0, largura=1.0)}
    m = Mundo(sala(4.0, janelas), Config(lidar_ruido=0.05, semente=1),
              Pose(2.0, 2.0, -1.0, 0.0))
    alcances, ang_min, inc = m.scan()
    i_norte = int((0.0 - ang_min) / inc)
    assert math.isinf(alcances[i_norte])
