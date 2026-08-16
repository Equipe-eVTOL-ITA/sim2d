"""
O mundo do Gazebo, gerado a partir do MESMO mapa.

POR QUE GERAR EM VEZ DE DESENHAR

A planta do labirinto ja e lida por dois programas: a missao (`casa.hpp`) e este
simulador (`mapa.py`). Desenhar o mundo do Gazebo a mao criaria uma TERCEIRA
copia das dimensoes -- e a que menos gente olha, porque um `.sdf` so e
conferido quando alguem repara que o drone bate onde nao devia.

As tres divergindo produzem o pior sintoma possivel: a missao acerta no sim2d,
erra no Gazebo, e nada aponta para a causa, porque cada arquivo esta certo
sozinho.

OS EIXOS MUDAM, E ESSA E A PARTE QUE ERRA

O mapa usa a convencao do voo: x para o NORTE, y para o LESTE (o plano x-y do
FRD). O Gazebo usa ENU: x para o LESTE, y para o NORTE. Trocar os dois nao da
erro nenhum -- da um labirinto espelhado, que parece plausivel na tela e poe
todas as janelas do lado errado.

    sdf.x = mapa.y        (leste)
    sdf.y = mapa.x        (norte)
    sdf.z para cima

O `test_sdf.py` trava isso com um comodo assimetrico, porque num quadrado a
troca e invisivel.
"""

from __future__ import annotations

import math
from xml.sax.saxutils import escape

from .mapa import Mapa


def gerar_modelo(mapa: Mapa, nome: str = "labirinto_fase4",
                 altura: float = 1.50, espessura: float = 0.05) -> str:
    """
    Devolve o labirinto como MODELO, para ser incluido num mundo que ja existe.

    E esta a forma que serve na pratica. O mundo da fase e mantido a mao pelo
    time -- arena, banner, plataformas de decolagem e pouso -- e gerar um mundo
    inteiro apagaria tudo isso. Aconteceu: sobrescrevi o `fase4.sdf` do
    repositorio de modelos com um mundo so de paredes, e so percebi porque o
    `git status` acusou o arquivo como MODIFICADO em vez de novo.

    Como modelo, o labirinto entra com uma linha:

        <include>
          <uri>model://labirinto_fase4</uri>
          <pose>x y 0 0 0 0</pose>
        </include>

    e a pose do include posiciona o labirinto dentro da arena, sem que o mapa
    precise saber onde a arena esta.
    """
    # LINKS, e nao modelos aninhados. O SDF exige que um modelo tenha ao menos
    # um `<link>` proprio, e um modelo cujo conteudo sao so outros modelos
    # falha ao carregar o MUNDO com uma mensagem que nao diz qual modelo:
    #
    #     Error Code 17: A model must have at least one link.
    #     Error Code 9: Failed to load a world.
    corpos = [_parede(i, seg, altura, espessura, como_link=True)
              for i, seg in enumerate(mapa.segmentos())]
    return _sem_travessao_duplo(f"""<?xml version="1.0" ?>
<!--
  GERADO pelo `gerar_sdf` do sim2d, no modo modelo. NAO EDITE A MAO.

  As dimensoes vem do mesmo YAML que a missao e o sim2d leem. Editar aqui cria
  uma terceira copia da planta.

  Eixos: o mapa usa x=norte, y=leste (FRD do voo); o Gazebo usa ENU. A conversao
  esta em sim2d/sdf.py e tem teste proprio.
-->
<sdf version="1.9">
  <model name="{escape(nome)}">
    <static>true</static>
{chr(10).join(corpos)}
  </model>
</sdf>
""")


def gerar_sdf(mapa: Mapa, nome: str = "labirinto", altura: float = 1.50,
              espessura: float = 0.05, escuro: bool = False) -> str:
    """
    Devolve o texto de um mundo SDF com as paredes derivadas do mapa.

    `altura` e `espessura` sao SUPOSICOES, como as dimensoes dos comodos: o
    edital nao as informa. A altura importa pouco para um LIDAR 2D e muito para
    a camera e para o efeito de solo; a espessura entra na folga das janelas, e
    portanto no unico numero que decide se a travessia e viavel.
    """
    corpos = []
    for i, seg in enumerate(mapa.segmentos()):
        corpos.append(_parede(i, seg, altura, espessura))

    # ILUMINADO por padrao, e o escuro atras de uma opcao.
    #
    # A prova acontece sem luz, e a primeira versao daqui saia escura por
    # fidelidade. So que o LIDAR nao se importa com luz nenhuma -- e esta fase
    # nao tem camera. A escuridao nao mudava um unico numero da simulacao, e
    # tornava impossivel VER o drone atravessando o labirinto, que e metade da
    # razao de abrir o Gazebo em vez de rodar o sim2d.
    #
    # Fidelidade que nao muda resultado e so custa depuracao nao e fidelidade.
    intensidade = 0.05 if escuro else 0.8

    return _sem_travessao_duplo(f"""<?xml version="1.0" ?>
<!--
  GERADO por `ros2 run sim2d gerar_sdf`. NAO EDITE A MAO.

  As dimensoes vem do mesmo YAML que a missao e o sim2d leem. Editar aqui cria
  uma terceira copia da planta, e a divergencia aparece como "funciona no sim2d
  e bate no Gazebo", sem nada apontando para a causa.

  Eixos: o mapa usa x=norte, y=leste (FRD do voo); o Gazebo usa ENU. A conversao
  esta em sim2d/sdf.py e tem teste proprio.
-->
<sdf version="1.9">
  <world name="{escape(nome)}">
    <!--
      Os valores do mundo `default` do PX4, e nao inventados: e com eles que o
      lockstep do SITL foi ajustado.
    -->
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>

    <!--
      A LISTA COMPLETA DE PLUGINS DE SENSOR, e nao so os quatro obvios.

      Cada sensor do drone precisa do SISTEMA correspondente carregado NO
      MUNDO. Sem eles o sensor existe no modelo, nao produz dado nenhum, e o
      PX4 recusa armar com uma mensagem que nao menciona o mundo:

          Preflight Fail: Accel Sensor 0 missing
          Preflight Fail: barometer 0 missing
          Preflight Fail: Gyro Sensor 0 missing
          Arming denied: Resolve system health failures first

      A primeira versao deste gerador trazia so Physics, UserCommands,
      SceneBroadcaster e Sensors. Isso bastava para o mundo carregar, para o
      `gz sdf -k` dizer "Valid" e para o LIDAR publicar. Tudo isso passou, e o
      drone nao armava.

      (Sem travessao duplo em comentario de XML: ele e ilegal. Errei isso hoje
      no package.xml do sim2d e de novo aqui; da segunda vez o teste de XML
      valido pegou na hora.)
    -->
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system"
            name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system"
            name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system"
            name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-navsat-system"
            name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-contact-system"
            name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-apply-link-wrench-system"
            name="gz::sim::systems::ApplyLinkWrench"/>
    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <!--
      Sem isto o NavSat nao tem de onde tirar latitude e longitude, e o GPS
      simulado nao existe. Os valores sao os do mundo `default` do PX4.
    -->
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>

    <light type="directional" name="sol">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>{intensidade} {intensidade} {intensidade} 1</diffuse>
      <specular>0 0 0 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="chao">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material>
            <ambient>0.15 0.28 0.12 1</ambient>
            <diffuse>0.22 0.45 0.18 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>

{chr(10).join(corpos)}
  </world>
</sdf>
""")


def _sem_travessao_duplo(sdf: str) -> str:
    """
    Recusa gerar XML com travessao duplo dentro de comentario.

    E ILEGAL em XML, e nao e teoria: errei isto tres vezes num unico dia --
    no package.xml do sim2d, no cabecalho do mundo, e no nome de uma opcao de
    linha de comando citada num comentario. Nas tres o arquivo saiu, pareceu
    bom, e so quebrou mais adiante.

    Um gerador que pode produzir XML invalido deve recusar-se a faze-lo, em vez
    de confiar em quem escreve o comentario.
    """
    import re
    for c in re.findall(r"<!--(.*?)-->", sdf, re.S):
        if "--" in c:
            trecho = c.strip().splitlines()[0][:70]
            raise ValueError(
                "travessao duplo dentro de comentario XML, que e ilegal: "
                f"'{trecho}'")
    return sdf


def _parede(i: int, seg, altura: float, espessura: float,
            como_link: bool = False) -> str:
    """
    Um segmento do mapa vira uma caixa estatica.

    `como_link` decide o involucro: um `<model>` proprio, para o modo mundo, ou
    um `<link>` do modelo do labirinto, para o modo modelo. O SDF exige que todo
    modelo tenha ao menos um link, entao um modelo feito so de modelos aninhados
    nao carrega.
    """
    # Centro e comprimento no referencial do MAPA.
    cx = (seg.x1 + seg.x2) / 2.0
    cy = (seg.y1 + seg.y2) / 2.0
    comprimento = math.hypot(seg.x2 - seg.x1, seg.y2 - seg.y1)
    # Angulo da parede no mapa, medido do norte para o leste.
    ang_mapa = math.atan2(seg.y2 - seg.y1, seg.x2 - seg.x1)

    # MAPA -> GAZEBO. x=norte,y=leste  ->  x=leste,y=norte.
    #
    # A posicao troca de componente. A guinada tambem inverte de sinal: no mapa
    # o angulo cresce do norte para o leste, e no ENU cresce do leste para o
    # norte. Sao a mesma rotacao vista de convencoes com maos trocadas.
    sx, sy = cy, cx
    yaw = math.pi / 2.0 - ang_mapa
    caixa = f"{comprimento:.4f} {espessura:.4f} {altura:.4f}"
    pose = f"{sx:.4f} {sy:.4f} {altura / 2.0:.4f} 0 0 {yaw:.6f}"
    corpo = f"""        <collision name="collision">
          <geometry><box><size>{caixa}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{caixa}</size></box></geometry>
          <material>
            <ambient>0.35 0.32 0.28 1</ambient>
            <diffuse>0.45 0.42 0.38 1</diffuse>
          </material>
        </visual>"""

    if como_link:
        return f"""    <link name="parede_{i:03d}">
      <pose>{pose}</pose>
{corpo}
    </link>"""

    return f"""    <model name="parede_{i:03d}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
{corpo}
      </link>
    </model>"""


def main(args=None) -> int:
    import argparse
    import sys

    from .lote import _resolver_mapa
    from .mapa import carregar

    ap = argparse.ArgumentParser(
        description="gera o mundo do Gazebo a partir do mapa do labirinto")
    ap.add_argument("mapa", help="YAML da planta, ou `pacote:arquivo`")
    ap.add_argument("-o", "--saida", help="arquivo .sdf (padrao: stdout)")
    ap.add_argument("--nome", default="labirinto")
    ap.add_argument("--altura", type=float, default=1.50,
                    help="altura das paredes, em metros (SUPOSICAO)")
    ap.add_argument("--espessura", type=float, default=0.05,
                    help="espessura das paredes; entra na folga das janelas")
    ap.add_argument("--escuro", action="store_true",
                    help="mundo sem luz, como a prova. O padrao e ILUMINADO: o "
                         "LIDAR nao se importa com luz, esta fase nao tem "
                         "camera, e no escuro nao da para ver o drone voando.")
    ap.add_argument("--modelo", action="store_true",
                    help="gera um MODELO para incluir num mundo existente, em "
                         "vez de um mundo inteiro. E o que serve quando o mundo "
                         "da fase ja tem arena e plataformas mantidas a mao.")
    ns = ap.parse_args(args)

    mapa = carregar(_resolver_mapa(ns.mapa))
    if ns.modelo:
        texto = gerar_modelo(mapa, ns.nome, ns.altura, ns.espessura)
    else:
        texto = gerar_sdf(mapa, ns.nome, ns.altura, ns.espessura,
                          escuro=ns.escuro)

    if ns.saida:
        with open(ns.saida, "w", encoding="utf-8") as f:
            f.write(texto)
        print(f"{len(mapa.segmentos())} paredes -> {ns.saida}", file=sys.stderr)
    else:
        print(texto)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
